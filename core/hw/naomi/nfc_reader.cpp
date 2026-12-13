/*
	Copyright 2026 Legired

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.

	Ported by its author from windowsloader's nfcreader.cpp and linuxloader's nfcReader.c (the parts written by the
	same author), released here under the license above, GPL version 2 or later.

	A real NFC card reader of the PC (nfc_reader.h). Four kinds of reader, each read by a thread that keeps the card now on it:
	- PC/SC (winscard.dll on Windows, libpcsclite.so.1 on Linux, loaded only when chosen): the reader's state waited
	  for (SCardGetStatusChange), the card's kind from its ATR (PC/SC part 3), its UID or IDm by FF CA 00 00 00; a MIFARE
	  Classic's sector 0 opened by FF 82 / FF 86 and read by FF B0. An ACR122U is read through its PN532 (CCID escape),
	  its own polling turned off;
	- an NXP PN532 on a serial port (HSU), InListPassiveTarget at 106 kbps type A then 212 kbps FeliCa, InDataExchange
	  for a MIFARE's authentication (60/61) and reads (30);
	- a Sega Aime reader on a serial port (E0 frames, D0 escaping): reset 62, radio on 40, poll 42, then for a MIFARE
	  select 43, the key 50 (Aime) or 54 (Banapass), authenticate 51 / 55 and read 52;
	- an AIC Pico (whowechina/aic_pico, read for its protocol only) on its "AIC Pico AIME Port" (USB vendor CAFF,
	  interface 5), spoken to as the Sega reader, found by itself when CardReaderDevice is empty (SetupAPI on Windows,
	  /sys/class/tty on Linux); a refused key reads 16 zeros (block 0 of zeros: refused) and leaves the card halted, so
	  the card is polled again before the Banapass key.
	The keys of sector 0: the Aime's "WCCFv2" (57 43 43 46 76 32) and the Banapass's (60 90 D0 06 32 F5).
 */
#include "nfc_reader.h"
#include "types.h"
#include "cfg/option.h"

#if !defined(LIBRETRO) && ((defined(_WIN32) && !defined(TARGET_UWP)) || (defined(__linux__) && !defined(__ANDROID__)))
#define NFC_READER_SUPPORTED
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef NFC_READER_SUPPORTED
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#else
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif
#endif

namespace nfc
{

static int strncasecmpPortable(const char *a, const char *b, size_t n)
{
	for (size_t i = 0; i < n; i++)
	{
		int ca = tolower((unsigned char)a[i]), cb = tolower((unsigned char)b[i]);
		if (ca != cb || ca == 0)
			return ca - cb;
	}
	return 0;
}

static int strcasecmpPortable(const char *a, const char *b)
{
	return strncasecmpPortable(a, b, (size_t)-1);
}

static const unsigned char aimeKey[6] = {0x57, 0x43, 0x43, 0x46, 0x76, 0x32};
static const unsigned char banaKey[6] = {0x60, 0x90, 0xD0, 0x06, 0x32, 0xF5};

// Never destroyed: a thread still running when the process exits finds them as they were
static std::mutex &lock = *new std::mutex;
static NfcCard kept;
static bool present = false;
static unsigned serialCount = 0;

// A reader's thread and what it reads: its own mode and device (the Pico's port found by the thread), unchanged by the
// options changing meanwhile; stop asks it to end, done says it has
struct Run
{
    std::atomic<bool> stop{false};
    std::atomic<bool> done{false};
    int mode = NFC_READER_EMULATED;
    char device[128] = {};
    std::vector<Run *> previous; // the readers before, joined by this thread before it opens the reader
    std::thread thread;
};
static thread_local Run *run = nullptr; // the reader's thread's own

// The emulator's thread only: started and stopped by nfcReaderUpdate() and nfcReaderStop()
static Run *current = nullptr;               // the reader running
static std::vector<Run *> retiring;          // readers asked to stop, not yet joined
static NfcReaderMode currentMode = NFC_READER_EMULATED;
static bool started = false;                   // nfcReaderUpdate() chose the reader
static std::string startedMode, startedDevice; // the options it was chosen with

static bool stopping()
{
    return run != nullptr && run->stop;
}

// The mode an option's value names
static int parseMode(const std::string& value)
{
    static const char *const names[] = {"EMULATED", "PCSC", "PN532", "SEGA", "PICO"};
    int m = NFC_READER_EMULATED;
    for (int i = 0; i < 5; i++)
        if (strcasecmpPortable(value.c_str(), names[i]) == 0)
            m = i;
    if (strcasecmpPortable(value.c_str(), "AIC_PICO") == 0)
        m = NFC_READER_PICO;
#ifndef NFC_READER_SUPPORTED
    if (m != NFC_READER_EMULATED)
        WARN_LOG(NAOMI, "nfc: CardReader = %s: real card readers are read on Windows and Linux only", value.c_str());
    m = NFC_READER_EMULATED;
#endif
    return m;
}

NfcReaderMode nfcReaderMode()
{
    return currentMode;
}

static uint64_t now()
{
    return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Cut short when the reader's thread is asked to stop
static void sleepMs(int ms)
{
    for (; ms > 0 && !stopping(); ms -= 50)
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min(ms, 50)));
}

// ---------------------------------------------------------------------------------------------------------------------
// The card kept

static int bcdValid(const unsigned char *b, int n)
{
    int nonzero = 0;
    for (int i = 0; i < n; i++)
    {
        if ((b[i] >> 4) > 9 || (b[i] & 15) > 9)
            return 0;
        nonzero |= b[i];
    }
    return nonzero != 0;
}

// The access code: block 2's when it is one, else the ID (big-endian) in decimal on 20 digits
static void cardFinish(NfcCard *c)
{
    if (c->type == NFC_CARD_MIFARE && c->blocksRead && bcdValid(c->blocks[2] + 6, 10))
    {
        memcpy(c->access, c->blocks[2] + 6, 10);
        return;
    }
    unsigned long long v = 0;
    const unsigned char *id = c->type == NFC_CARD_FELICA ? c->idm : c->uid;
    int n = c->type == NFC_CARD_FELICA ? 8 : (c->uidLength < 8 ? c->uidLength : 8);
    for (int i = 0; i < n; i++)
        v = v << 8 | id[i];
    char digits[24];
    snprintf(digits, sizeof(digits), "%020llu", v);
    for (int i = 0; i < 10; i++)
        c->access[i] = (unsigned char)((digits[i * 2] - '0') << 4 | (digits[i * 2 + 1] - '0'));
}

void nfcAccessDigits(const NfcCard *card, char out[21])
{
    for (int i = 0; i < 10; i++)
    {
        out[i * 2] = (char)('0' + (card->access[i] >> 4) % 10);
        out[i * 2 + 1] = (char)('0' + (card->access[i] & 15) % 10);
    }
    out[20] = 0;
}

static void chipHex(const NfcCard *card, char out[33])
{
    const unsigned char *id = card->type == NFC_CARD_FELICA ? card->idm : card->uid;
    int n = card->type == NFC_CARD_FELICA ? 8 : card->uidLength;
    for (int i = 0; i < 16; i++)
        snprintf(out + i * 2, 3, "%02X", i < n ? id[i] : 0);
    out[32] = 0;
}

// A card the reader lost is kept 3 s: the ACR122U loses a FeliCa and finds it again many times a second. The same card
// found again within them is the one kept; another one replaces it
#define CARD_HOLD_MS 3000
static uint64_t leftAt = 0; // when the reader lost the card kept, 0 while it is on it

// The card held gone for good once its 3 s are past (under the lock)
static void cardExpire()
{
    if (present && leftAt && now() - leftAt >= CARD_HOLD_MS)
    {
        present = false;
        leftAt = 0;
        NOTICE_LOG(NAOMI, "nfc: card taken off the reader");
    }
}

// A MIFARE Classic whose sector 0 could not be read (the card badly put, moved off the field): read again this many
// times, the last tries within a few seconds, before its access code is made of its ID. Else one card read badly once
// would give two codes, two card files
#define SECTOR0_TRIES 6
#define SECTOR0_TRIES_MS 3000
static unsigned char retryUid[10];
static int retryUidLength = 0, retryCount = 0;
static uint64_t retryAt = 0;

// The card now on the reader, NULL for none. False when the card is not taken yet (its sector 0 to be read again):
// what was on the reader before stays
static bool publish(NfcCard *c)
{
    std::lock_guard<std::mutex> guard(lock);
    cardExpire();
    if (!c)
    {
        if (present && !leftAt)
            leftAt = now() | 1;
        return true;
    }
    bool same = present && kept.type == c->type && kept.uidLength == c->uidLength && !memcmp(kept.uid, c->uid, c->uidLength);
    if (!same && c->type == NFC_CARD_MIFARE && c->sectorFailed)
    {
        uint64_t t = now();
        if (retryUidLength != c->uidLength || memcmp(retryUid, c->uid, c->uidLength) || t - retryAt > SECTOR0_TRIES_MS)
        {
            memcpy(retryUid, c->uid, c->uidLength);
            retryUidLength = c->uidLength;
            retryCount = 0;
        }
        retryAt = t;
        if (++retryCount < SECTOR0_TRIES)
            return false;
        WARN_LOG(NAOMI, "nfc: a MIFARE whose sector 0 could not be read (%d tries): its access code made of its ID", retryCount);
    }
    retryUidLength = 0;
    {
        cardFinish(c);
        leftAt = 0;
        if (!same)
        {
            serialCount++;
            char digits[21], chip[33];
            nfcAccessDigits(c, digits);
            chipHex(c, chip);
            NOTICE_LOG(NAOMI, "nfc: card on the reader: %s, ID %.*s, access code %s (%s)",
                     c->type == NFC_CARD_FELICA ? "FeliCa" : "MIFARE", (c->type == NFC_CARD_FELICA ? 8 : c->uidLength) * 2,
                     chip, digits,
                     c->blocksRead ? (c->banapass ? "block 2, Banapass key" : "block 2, Aime key") : "made of the card's ID");
        }
        else if (kept.blocksRead && !c->blocksRead) // a read that failed this time: the card's blocks kept
        {
            memcpy(c->blocks, kept.blocks, sizeof(c->blocks));
            c->blocksRead = 1;
            c->banapass = kept.banapass;
            memcpy(c->access, kept.access, sizeof(c->access));
        }
        kept = *c;
        kept.serial = serialCount;
        present = true;
    }
    return true;
}

// The card the thread sees again: unchanged when it is the one kept (its blocks not read again)
static bool stillThere(const unsigned char *uid, int n)
{
    lock.lock();
    bool same = present && kept.uidLength == n && !memcmp(kept.uid, uid, n);
    lock.unlock();
    return same;
}

static unsigned currentSerial()
{
    lock.lock();
    unsigned s = serialCount;
    lock.unlock();
    return s;
}

// Whether text has part in it, the case not minded
static int containsI(const char *text, const char *part)
{
    size_t n = strlen(part);
    for (; *text; text++)
        if (strncasecmpPortable(text, part, n) == 0)
            return 1;
    return n == 0;
}

#ifdef NFC_READER_SUPPORTED

// ---------------------------------------------------------------------------------------------------------------------
// PC/SC, loaded when chosen: the same functions on Windows (winscard.dll, the A ones) and Linux (pcsc-lite)

#ifdef _WIN32
#define PCSC_API WINAPI
#define PCSC_LIBRARY "winscard.dll"
#define PCSC_A "A"
typedef uintptr_t PcscHandle;
#define PCSC_ATR_MAX 36
#define PCSC_ESCAPE 0x00313520UL // SCARD_CTL_CODE(3500): CTL_CODE(FILE_DEVICE_SMARTCARD, 3500, METHOD_BUFFERED, 0)
#else
#define PCSC_API
#define PCSC_LIBRARY "libpcsclite.so.1"
#define PCSC_A ""
typedef long PcscHandle;
#define PCSC_ATR_MAX 33
#define PCSC_ESCAPE 0x42000DACUL // pcsc-lite's SCARD_CTL_CODE(3500)
#endif

typedef unsigned long PcscDword;
typedef long PcscLong;

typedef struct
{
    const char *szReader;
    void *pvUserData;
    PcscDword dwCurrentState;
    PcscDword dwEventState;
    PcscDword cbAtr;
    unsigned char rgbAtr[PCSC_ATR_MAX];
} PcscReaderState;

typedef struct
{
    PcscDword dwProtocol;
    PcscDword cbPciLength;
} PcscIoRequest;

#define SC_SUCCESS 0UL
#define SC_E_INVALID_HANDLE 0x80100003UL
#define SC_E_TIMEOUT 0x8010000AUL
#define SC_E_NO_SERVICE 0x8010001DUL
#define SC_E_SERVICE_STOPPED 0x8010001EUL
#define SC_SCOPE_USER 0
#define SC_SHARE_SHARED 2
#define SC_SHARE_DIRECT 3
#define SC_PROTOCOL_T0 1
#define SC_PROTOCOL_T1 2
#define SC_LEAVE_CARD 0
#define SC_RESET_CARD 1
#define SC_STATE_UNAWARE 0x0000
#define SC_STATE_CHANGED 0x0002
#define SC_STATE_PRESENT 0x0020

static struct
{
    PcscLong(PCSC_API *EstablishContext)(PcscDword, const void *, const void *, PcscHandle *);
    PcscLong(PCSC_API *ReleaseContext)(PcscHandle);
    PcscLong(PCSC_API *ListReaders)(PcscHandle, const char *, char *, PcscDword *);
    PcscLong(PCSC_API *Connect)(PcscHandle, const char *, PcscDword, PcscDword, PcscHandle *, PcscDword *);
    PcscLong(PCSC_API *Reconnect)(PcscHandle, PcscDword, PcscDword, PcscDword, PcscDword *);
    PcscLong(PCSC_API *Disconnect)(PcscHandle, PcscDword);
    PcscLong(PCSC_API *Status)(PcscHandle, char *, PcscDword *, PcscDword *, PcscDword *, unsigned char *, PcscDword *);
    PcscLong(PCSC_API *GetStatusChange)(PcscHandle, PcscDword, PcscReaderState *, PcscDword);
    PcscLong(PCSC_API *Control)(PcscHandle, PcscDword, const void *, PcscDword, void *, PcscDword, PcscDword *);
    PcscLong(PCSC_API *Transmit)(PcscHandle, const PcscIoRequest *, const unsigned char *, PcscDword, PcscIoRequest *,
                                 unsigned char *, PcscDword *);
} sc;

static void *pcscFunction(void *lib, const char *name)
{
#ifdef _WIN32
    return (void *)GetProcAddress((HMODULE)lib, name);
#else
    return dlsym(lib, name);
#endif
}

static bool pcscLoad()
{
#ifdef _WIN32
    void *lib = (void *)LoadLibraryA(PCSC_LIBRARY);
#else
    void *lib = dlopen(PCSC_LIBRARY, RTLD_NOW);
    if (!lib)
        lib = dlopen("libpcsclite.so", RTLD_NOW);
#endif
    if (!lib)
    {
        ERROR_LOG(NAOMI, "nfc: %s cannot be loaded: no PC/SC reader", PCSC_LIBRARY);
        return false;
    }
#define SC_LOAD(field, name) \
    if (!(*(void **)&sc.field = pcscFunction(lib, name))) \
    { \
        ERROR_LOG(NAOMI, "nfc: %s has no %s: no PC/SC reader", PCSC_LIBRARY, name); \
        return false; \
    }
    SC_LOAD(EstablishContext, "SCardEstablishContext");
    SC_LOAD(ReleaseContext, "SCardReleaseContext");
    SC_LOAD(ListReaders, "SCardListReaders" PCSC_A);
    SC_LOAD(Connect, "SCardConnect" PCSC_A);
    SC_LOAD(Reconnect, "SCardReconnect");
    SC_LOAD(Disconnect, "SCardDisconnect");
    SC_LOAD(Status, "SCardStatus" PCSC_A);
    SC_LOAD(GetStatusChange, "SCardGetStatusChange" PCSC_A);
    SC_LOAD(Control, "SCardControl");
    SC_LOAD(Transmit, "SCardTransmit");
#undef SC_LOAD
    return true;
}

static int pcscVerbose = 0; // the card's tries logged in detail for its first read only

static void logHex(const char *what, const unsigned char *b, unsigned long n)
{
    char text[3 * 64 + 1];
    int k = 0;
    for (unsigned long i = 0; i < n && i < 64; i++)
        k += snprintf(text + k, sizeof(text) - k, "%02X ", b[i]);
    text[k] = 0;
    INFO_LOG(NAOMI, "%s (%lu bytes): %s", what, n, text);
}

static void pcscPci(PcscIoRequest *pci, PcscDword protocol)
{
    pci->dwProtocol = protocol == SC_PROTOCOL_T0 ? SC_PROTOCOL_T0 : SC_PROTOCOL_T1;
    pci->cbPciLength = sizeof(*pci);
}

// An APDU: 1 when the card answered 90 00, its data's length in *n; *sw the status words (or the error's code)
static int pcscApduSw(PcscHandle h, PcscDword protocol, const unsigned char *cmd, PcscDword length, unsigned char *out,
                      PcscDword *n, unsigned long *sw)
{
    unsigned char buf[264];
    PcscDword got = sizeof(buf);
    PcscIoRequest pci;
    pcscPci(&pci, protocol);
    unsigned long r = (unsigned long)sc.Transmit(h, &pci, cmd, length, NULL, buf, &got);
    if (sw)
        *sw = r != SC_SUCCESS ? r : got >= 2 ? (unsigned long)(buf[got - 2] << 8 | buf[got - 1]) : 0;
    if (r != SC_SUCCESS || got < 2 || buf[got - 2] != 0x90 || buf[got - 1] != 0x00)
        return 0;
    if (out && n)
    {
        PcscDword k = got - 2 < *n ? got - 2 : *n;
        memcpy(out, buf, k);
        *n = k;
    }
    return 1;
}

static int pcscApdu(PcscHandle h, PcscDword protocol, const unsigned char *cmd, PcscDword length, unsigned char *out,
                    PcscDword *n)
{
    return pcscApduSw(h, protocol, cmd, length, out, n, NULL);
}

// A MIFARE Classic's sector 0 with one key and one key type (60 A, 61 B)
static int pcscMifareSector0(PcscHandle h, PcscDword protocol, const unsigned char *key, unsigned char type, NfcCard *c)
{
    unsigned char load[11] = {0xFF, 0x82, 0x00, 0x00, 0x06};
    memcpy(load + 5, key, 6);
    unsigned char auth[10] = {0xFF, 0x86, 0x00, 0x00, 0x05, 0x01, 0x00, 0x02, type, 0x00};
    if (!pcscApdu(h, protocol, load, sizeof(load), NULL, NULL) || !pcscApdu(h, protocol, auth, sizeof(auth), NULL, NULL))
        return 0;
    for (int b = 0; b < 3; b++)
    {
        unsigned char read[5] = {0xFF, 0xB0, 0x00, (unsigned char)b, 0x10};
        PcscDword n = 16;
        if (!pcscApdu(h, protocol, read, sizeof(read), c->blocks[b], &n) || n != 16)
            return 0;
    }
    return 1;
}

// A FeliCa polled through the ACR122U's own PN532 (FF 00 00 00 Lc, InListPassiveTarget at 212 then 424 kbps, system
// code FFFF), over the card's connection or the reader's own one (SCARD_SHARE_DIRECT: SCardControl, the CCID escape)
static int pcscFelicaDirect(PcscHandle h, PcscDword protocol, int direct, NfcCard *c)
{
    for (int rate = 1; rate <= 2; rate++)
    {
        unsigned char cmd[14] = {0xFF, 0x00, 0x00, 0x00, 0x09, 0xD4, 0x4A, 0x01, (unsigned char)rate, 0x00, 0xFF, 0xFF, 0x01, 0x00};
        unsigned char a[64];
        PcscDword got = 0;
        unsigned long r;
        if (direct)
            r = (unsigned long)sc.Control(h, PCSC_ESCAPE, cmd, sizeof(cmd), a, sizeof(a), &got);
        else
        {
            PcscIoRequest pci;
            pcscPci(&pci, protocol);
            got = sizeof(a);
            r = (unsigned long)sc.Transmit(h, &pci, cmd, sizeof(cmd), NULL, a, &got);
        }
        if (pcscVerbose)
        {
            if (r != SC_SUCCESS)
                INFO_LOG(NAOMI, "nfc:   FeliCa poll at %d kbps through the reader's PN532 (%s): error %08lX", rate == 1 ? 212 : 424,
                         direct ? "escape" : "card link", r);
            else
                logHex(rate == 1 ? "nfc:   FeliCa poll 212 kbps answered" : "nfc:   FeliCa poll 424 kbps answered", a, got);
        }
        // D5 4B nb tg len 01 IDm(8) PMm(8) ... 90 00
        if (r == SC_SUCCESS && got >= 22 && a[0] == 0xD5 && a[1] == 0x4B && a[2] >= 1 && a[5] == 0x01)
        {
            memset(c, 0, sizeof(*c));
            c->type = NFC_CARD_FELICA;
            memcpy(c->idm, a + 6, 8);
            memcpy(c->pmm, a + 14, 8);
            memcpy(c->uid, c->idm, 8);
            c->uidLength = 8;
            return 1;
        }
    }
    return 0;
}

// The card just put on the reader: 1 when read
static int pcscRead(PcscHandle ctx, const char *reader, PcscDword readerState, NfcCard *c)
{
    PcscHandle h;
    PcscDword protocol = 0;
    memset(c, 0, sizeof(*c));
    unsigned long r = (unsigned long)sc.Connect(ctx, reader, SC_SHARE_SHARED, SC_PROTOCOL_T0 | SC_PROTOCOL_T1, &h, &protocol);
    if (r != SC_SUCCESS)
    {
        if (pcscVerbose)
            INFO_LOG(NAOMI, "nfc: a card on the reader (state %08lX), its connection refused: %08lX; trying the reader's own "
                     "FeliCa poll",
                     (unsigned long)readerState, r);
        PcscDword unused = 0;
        if ((unsigned long)sc.Connect(ctx, reader, SC_SHARE_DIRECT, 0, &h, &unused) != SC_SUCCESS)
            return 0;
        int ok = pcscFelicaDirect(h, 0, 1, c);
        sc.Disconnect(h, SC_LEAVE_CARD);
        return ok;
    }
    unsigned char atr[40];
    char readerName[256];
    PcscDword atrLength = sizeof(atr), state = 0, nameLength = sizeof(readerName);
    if ((unsigned long)sc.Status(h, readerName, &nameLength, &state, &protocol, atr, &atrLength) != SC_SUCCESS)
        atrLength = 0;
    if (pcscVerbose)
        logHex("nfc: a card on the reader, its ATR", atr, atrLength);
    int standard = -1, name = -1;
    for (PcscDword i = 0; i + 7 < atrLength; i++)
        if (atr[i] == 0xA0 && atr[i + 1] == 0x00 && atr[i + 2] == 0x00 && atr[i + 3] == 0x03 && atr[i + 4] == 0x06)
        {
            standard = atr[i + 5];
            name = atr[i + 6] << 8 | atr[i + 7];
            break;
        }
    int felica = standard == 0x11 || name == 0x003B;
    static const unsigned char getUid[5] = {0xFF, 0xCA, 0x00, 0x00, 0x00};
    unsigned char uid[16];
    PcscDword n = sizeof(uid);
    unsigned long sw = 0;
    if (!pcscApduSw(h, protocol, getUid, sizeof(getUid), uid, &n, &sw) || n == 0 || (felica && n != 8))
    {
        if (pcscVerbose)
            INFO_LOG(NAOMI, "nfc:   its ID (FF CA 00 00 00): %s %04lX, %lu bytes%s", sw > 0xFFFF ? "error" : "status", sw,
                     (unsigned long)n, felica ? " (a FeliCa: its IDm through the reader's PN532)" : "");
        int ok = pcscFelicaDirect(h, protocol, 0, c);
        sc.Disconnect(h, SC_LEAVE_CARD);
        return ok;
    }
    c->uidLength = n < sizeof(c->uid) ? (int)n : (int)sizeof(c->uid);
    memcpy(c->uid, uid, c->uidLength);
    if (felica || (standard < 0 && n == 8))
    {
        c->type = NFC_CARD_FELICA;
        memcpy(c->idm, uid, 8);
        static const unsigned char getPmm[5] = {0xFF, 0xCA, 0x01, 0x00, 0x00};
        unsigned char pmm[16];
        PcscDword k = sizeof(pmm);
        if (pcscApdu(h, protocol, getPmm, sizeof(getPmm), pmm, &k) && k == 8)
            memcpy(c->pmm, pmm, 8);
    }
    else
    {
        c->type = NFC_CARD_MIFARE;
        // A MIFARE Classic: sector 0 with the Aime's key, then the Banapass's, each as key B then key A; a card left
        // halted by a refused key is woken by a reset
        if (name == 0x0001 || name == 0x0002 || name == 0x0026 || standard < 0)
        {
            const unsigned char *keys[2] = {aimeKey, banaKey};
            for (int k = 0; k < 4 && !c->blocksRead; k++)
            {
                if (pcscMifareSector0(h, protocol, keys[k / 2], (unsigned char)(k % 2 ? 0x60 : 0x61), c))
                {
                    c->blocksRead = 1;
                    c->banapass = k >= 2;
                }
                else
                    sc.Reconnect(h, SC_SHARE_SHARED, SC_PROTOCOL_T0 | SC_PROTOCOL_T1, SC_RESET_CARD, &protocol);
            }
            c->sectorFailed = !c->blocksRead;
            if (!c->blocksRead && pcscVerbose)
                INFO_LOG(NAOMI, "nfc:   a MIFARE whose sector 0 opens with neither the Aime's nor the Banapass's key");
        }
    }
    sc.Disconnect(h, SC_LEAVE_CARD);
    return 1;
}

// The ACR122U, read by the loader itself through its PN532 (CCID escape) every 250 ms, its own polling turned off (Set
// PICC Operating Parameter, FF 00 51: bit 7): its own polling found a FeliCa, lost it at once and found it again
// without end. A new card gets one short beep. On Linux, pcsc-lite's CCID driver must allow the escape commands
// (ifdDriverOptions 0x0001); else the reader is read as any PC/SC one.

// A PN532 command (D4, the command, its data) through the reader: the answer from D5 on, its length; -1 when the reader
// did not answer (gone)
static int acr122Pn532(PcscHandle h, const unsigned char *d, int n, unsigned char *out, int room)
{
    unsigned char cmd[64] = {0xFF, 0x00, 0x00, 0x00, (unsigned char)n}, a[300];
    memcpy(cmd + 5, d, n);
    PcscDword got = 0;
    if ((unsigned long)sc.Control(h, PCSC_ESCAPE, cmd, 5 + n, a, sizeof(a), &got) != SC_SUCCESS)
        return -1;
    if (got < 2 || a[got - 2] != 0x90 || a[got - 1] != 0x00)
        return 0;
    int k = (int)got - 2 < room ? (int)got - 2 : room;
    memcpy(out, a, k);
    return k >= 2 && out[0] == 0xD5 ? k : 0;
}

// A reader's own command (FF 00 5x ...): 1 when it answered 90 xx, its byte in *value
static int acr122Command(PcscHandle h, unsigned char ins, unsigned char p2, int *value)
{
    unsigned char cmd[5] = {0xFF, 0x00, ins, p2, 0x00}, a[16];
    PcscDword got = 0;
    if ((unsigned long)sc.Control(h, PCSC_ESCAPE, cmd, sizeof(cmd), a, sizeof(a), &got) != SC_SUCCESS || got < 2 ||
        a[0] != 0x90)
        return 0;
    if (value)
        *value = a[1];
    return 1;
}

static int acr122Sector0(PcscHandle h, const NfcCard *c, const unsigned char *key, unsigned char type,
                         unsigned char blocks[3][16])
{
    unsigned char cmd[16] = {0xD4, 0x40, 0x01, type, 0x02}, a[64];
    memcpy(cmd + 5, key, 6);
    memcpy(cmd + 11, c->uid + (c->uidLength == 7 ? 3 : 0), 4);
    int n = acr122Pn532(h, cmd, 15, a, sizeof(a));
    if (n < 3 || a[2] != 0x00)
        return 0;
    for (int b = 0; b < 3; b++)
    {
        unsigned char read[5] = {0xD4, 0x40, 0x01, 0x30, (unsigned char)b};
        n = acr122Pn532(h, read, sizeof(read), a, sizeof(a));
        if (n < 19 || a[2] != 0x00)
            return 0;
        memcpy(blocks[b], a + 3, 16);
    }
    return 1;
}

// The reader read by the loader until it is gone: 0 when it cannot be (another reader, a driver refusing the escape)
static int acr122Loop(PcscHandle ctx, const char *reader)
{
    if (!containsI(reader, "ACR122"))
        return 0;
    PcscHandle h;
    PcscDword protocol = 0;
    unsigned long r = (unsigned long)sc.Connect(ctx, reader, SC_SHARE_DIRECT, 0, &h, &protocol);
    if (r != SC_SUCCESS)
    {
        INFO_LOG(NAOMI, "nfc: ACR122U: its own connection refused (%08lX): read as any PC/SC reader", r);
        return 0;
    }
    int old = -1;
    if (!acr122Command(h, 0x50, 0x00, &old))
    {
        INFO_LOG(NAOMI, "nfc: ACR122U: its polling setting cannot be read (escape commands refused): read as any PC/SC reader");
        sc.Disconnect(h, SC_LEAVE_CARD);
        return 0;
    }
    int changed = old;
    if ((old & 0x80) && !acr122Command(h, 0x51, (unsigned char)(old & 0x7F), &changed))
    {
        INFO_LOG(NAOMI, "nfc: ACR122U: its polling setting cannot be changed: read as any PC/SC reader");
        sc.Disconnect(h, SC_LEAVE_CARD);
        return 0;
    }
    static const unsigned char retries[] = {0xD4, 0x32, 0x05, 0xFF, 0x01, 0x01};
    unsigned char a[64];
    acr122Pn532(h, retries, sizeof(retries), a, sizeof(a));
    NOTICE_LOG(NAOMI, "nfc: ACR122U read by the loader every 250 ms (its own polling off: setting %02X -> %02X)", old, old & 0x7F);
    const unsigned char *keys[2] = {aimeKey, banaKey};
    int n = 0;
    while (!stopping())
    {
        static const unsigned char listA[] = {0xD4, 0x4A, 0x01, 0x00};
        static const unsigned char listF212[] = {0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00};
        static const unsigned char listF424[] = {0xD4, 0x4A, 0x01, 0x02, 0x00, 0xFF, 0xFF, 0x01, 0x00};
        static const unsigned char release[] = {0xD4, 0x52, 0x00};
        NfcCard c;
        memset(&c, 0, sizeof(c));
        int found = 0;
        n = acr122Pn532(h, listA, sizeof(listA), a, sizeof(a));
        if (n < 0)
            break;
        if (n >= 8 && a[2] >= 1)
        {
            c.type = NFC_CARD_MIFARE;
            c.uidLength = a[7] < 10 ? a[7] : 10;
            memcpy(c.uid, a + 8, c.uidLength);
            if (!stillThere(c.uid, c.uidLength) && (a[6] & 0x08))
            {
                for (int k = 0; k < 4 && !c.blocksRead; k++)
                {
                    if (k)
                        acr122Pn532(h, listA, sizeof(listA), a, sizeof(a)); // selected again after a refused key
                    if (acr122Sector0(h, &c, keys[k / 2], (unsigned char)(k % 2 ? 0x60 : 0x61), c.blocks))
                    {
                        c.blocksRead = 1;
                        c.banapass = k >= 2;
                    }
                }
                c.sectorFailed = !c.blocksRead;
            }
            found = 1;
        }
        else
            for (int rate = 0; rate < 2 && !found; rate++)
            {
                n = acr122Pn532(h, rate ? listF424 : listF212, sizeof(listF212), a, sizeof(a));
                if (n < 0)
                    break;
                if (n >= 22 && a[2] >= 1 && a[5] == 0x01)
                {
                    c.type = NFC_CARD_FELICA;
                    memcpy(c.idm, a + 6, 8);
                    memcpy(c.pmm, a + 14, 8);
                    memcpy(c.uid, c.idm, 8);
                    c.uidLength = 8;
                    found = 1;
                }
            }
        if (n < 0)
            break;
        if (found)
        {
            unsigned before = currentSerial();
            publish(&c);
            if (currentSerial() != before) // one short beep (100 ms), the LEDs left as they are
            {
                static const unsigned char beep[9] = {0xFF, 0x00, 0x40, 0x00, 0x04, 0x01, 0x00, 0x01, 0x01};
                PcscDword got = 0;
                sc.Control(h, PCSC_ESCAPE, beep, sizeof(beep), a, sizeof(a), &got);
            }
        }
        else
            publish(NULL);
        acr122Pn532(h, release, sizeof(release), a, sizeof(a));
        sleepMs(250);
    }
    sc.Disconnect(h, SC_LEAVE_CARD);
    publish(NULL);
    NOTICE_LOG(NAOMI, "nfc: ACR122U gone: looked for again");
    return 1;
}

static int pcscThread(void *unused)
{
    (void)unused;
    if (!pcscLoad())
        return 0;
    PcscHandle ctx = 0;
    int told = 0;
    while (!stopping())
    {
        if (!ctx && (unsigned long)sc.EstablishContext(SC_SCOPE_USER, NULL, NULL, &ctx) != SC_SUCCESS)
        {
            if (!told++)
                NOTICE_LOG(NAOMI, "nfc: PC/SC unavailable (the Smart Card service, pcscd on Linux): no real card");
            ctx = 0;
            sleepMs(3000);
            continue;
        }
        char readers[4096];
        PcscDword length = sizeof(readers);
        unsigned long r = (unsigned long)sc.ListReaders(ctx, NULL, readers, &length);
        const char *reader = NULL;
        for (const char *p = readers; r == SC_SUCCESS && *p; p += strlen(p) + 1)
        {
            if (!run->device[0] || containsI(p, run->device))
            {
                reader = p;
                break;
            }
        }
        if (!reader)
        {
            if (!told++)
                NOTICE_LOG(NAOMI, "nfc: no PC/SC reader%s%s%s found yet (plug one in: it is looked for again)",
                         run->device[0] ? " named \"" : "", run->device, run->device[0] ? "\"" : "");
            if (r == SC_E_SERVICE_STOPPED || r == SC_E_NO_SERVICE)
            {
                sc.ReleaseContext(ctx);
                ctx = 0;
            }
            sleepMs(2000);
            continue;
        }
        told = 0;
        char name[256];
        snprintf(name, sizeof(name), "%s", reader);
        NOTICE_LOG(NAOMI, "nfc: PC/SC reader \"%s\"", name);
        if (acr122Loop(ctx, name))
        {
            sleepMs(1000);
            continue;
        }
        PcscReaderState rs;
        memset(&rs, 0, sizeof(rs));
        rs.szReader = name;
        rs.dwCurrentState = SC_STATE_UNAWARE;
        int read = 0, tries = 0;
        while (!stopping())
        {
            r = (unsigned long)sc.GetStatusChange(ctx, 250, &rs, 1); // short: a stop seen within it
            if (r != SC_SUCCESS && r != SC_E_TIMEOUT)
                break; // the reader gone, the service stopped: looked for again
            if (r == SC_SUCCESS)
            {
                rs.dwCurrentState = rs.dwEventState & ~(PcscDword)SC_STATE_CHANGED;
                if (!(rs.dwEventState & SC_STATE_PRESENT))
                {
                    if (tries >= 20 && !read)
                        INFO_LOG(NAOMI, "nfc: the card taken off the reader, never read (%d tries)", tries);
                    publish(NULL);
                    read = 0;
                    tries = 0;
                }
            }
            if (!(rs.dwCurrentState & SC_STATE_PRESENT) || read)
                continue;
            NfcCard c;
            lock.lock();
            bool held = present;
            lock.unlock();
            pcscVerbose = tries == 0 && !held;
            if (pcscRead(ctx, name, rs.dwCurrentState, &c))
            {
                if (publish(&c))
                    read = 1; // else read again (its sector 0)
            }
            else if (++tries % 20 == 0)
                INFO_LOG(NAOMI, "nfc: the card on the reader still unread after %d tries (state %08lX)", tries,
                         (unsigned long)rs.dwCurrentState);
            pcscVerbose = 0;
        }
        publish(NULL);
        if (stopping())
            break;
        NOTICE_LOG(NAOMI, "nfc: PC/SC reader \"%s\" lost (%08lX)", name, r);
        if (r == SC_E_SERVICE_STOPPED || r == SC_E_NO_SERVICE || r == SC_E_INVALID_HANDLE)
        {
            sc.ReleaseContext(ctx);
            ctx = 0;
        }
        sleepMs(1000);
    }
    if (ctx)
        sc.ReleaseContext(ctx);
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------------
// Serial readers: COM5 (Windows) or /dev/ttyUSB0 (Linux), ":38400" after it for another speed

#ifdef _WIN32
typedef HANDLE Port;
#define NO_PORT INVALID_HANDLE_VALUE
#else
typedef int Port;
#define NO_PORT (-1)
static speed_t baudFlag(int baud)
{
    switch (baud)
    {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        default:
            return B115200;
    }
}
#endif

static Port serialOpen(int defaultBaud)
{
    char port[128];
    snprintf(port, sizeof(port), "%s", run->device);
    int baud = defaultBaud;
    char *colon = strrchr(port, ':');
    if (colon)
    {
        *colon = 0;
        if (atoi(colon + 1) > 0)
            baud = atoi(colon + 1);
    }
    if (!port[0])
        return NO_PORT;
#ifdef _WIN32
    char path[160];
    snprintf(path, sizeof(path), "\\\\.\\%s", port);
    HANDLE h = CreateFileA(path, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
    if (h == INVALID_HANDLE_VALUE)
        return h;
    DCB dcb;
    memset(&dcb, 0, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    GetCommState(h, &dcb);
    dcb.BaudRate = (DWORD)baud;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fOutxCtsFlow = dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fOutX = dcb.fInX = FALSE;
    SetCommState(h, &dcb);
    COMMTIMEOUTS t;
    memset(&t, 0, sizeof(t));
    t.ReadIntervalTimeout = MAXDWORD;
    t.ReadTotalTimeoutMultiplier = MAXDWORD;
    t.ReadTotalTimeoutConstant = 20; // a read returns as soon as a byte came, or after 20 ms
    t.WriteTotalTimeoutConstant = 200;
    SetCommTimeouts(h, &t);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
#else
    int h = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (h < 0)
        return NO_PORT;
    struct termios tio;
    memset(&tio, 0, sizeof(tio));
    tcgetattr(h, &tio);
    cfmakeraw(&tio);
    cfsetispeed(&tio, baudFlag(baud));
    cfsetospeed(&tio, baudFlag(baud));
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    tcsetattr(h, TCSANOW, &tio);
    tcflush(h, TCIOFLUSH);
#endif
    NOTICE_LOG(NAOMI, "nfc: serial reader on %s, %d bauds", port, baud);
    return h;
}

static void serialClose(Port h)
{
#ifdef _WIN32
    CloseHandle(h);
#else
    close(h);
#endif
}

static int serialWrite(Port h, const unsigned char *b, int n)
{
#ifdef _WIN32
    DWORD done = 0;
    return WriteFile(h, b, (DWORD)n, &done, NULL) && (int)done == n;
#else
    int sent = 0;
    uint64_t deadline = now() + 200;
    while (sent < n)
    {
        ssize_t k = write(h, b + sent, n - sent);
        if (k > 0)
            sent += (int)k;
        else if (k < 0 && errno != EAGAIN && errno != EINTR)
            return 0;
        else if (now() >= deadline)
            return 0;
        else
            sleepMs(1);
    }
    return 1;
#endif
}

// One byte before the deadline, -1 none, -2 the port lost
static int serialByte(Port h, uint64_t deadline)
{
    for (;;)
    {
        unsigned char b;
#ifdef _WIN32
        DWORD got = 0;
        if (!ReadFile(h, &b, 1, &got, NULL))
            return -2;
        if (got)
            return b;
#else
        ssize_t got = read(h, &b, 1);
        if (got == 1)
            return b;
        if (got == 0 || (got < 0 && errno != EAGAIN && errno != EINTR))
        {
            // a USB serial port unplugged reads 0 bytes or EIO at once, again and again
            if (got < 0 || now() >= deadline)
                return got < 0 ? -2 : -1;
        }
        sleepMs(1);
#endif
        if (now() >= deadline)
            return -1;
    }
}

// ---- NXP PN532 (HSU) ----

// A command (D4, the command, its data): the answer's data from D5 on, its length; -1 none, -2 the port lost
static int pn532Command(Port h, const unsigned char *d, int n, unsigned char *out, int room, uint32_t timeoutMs)
{
    unsigned char f[300];
    f[0] = 0x00, f[1] = 0x00, f[2] = 0xFF, f[3] = (unsigned char)n, f[4] = (unsigned char)(0x100 - n);
    unsigned char sum = 0;
    for (int i = 0; i < n; i++)
    {
        f[5 + i] = d[i];
        sum += d[i];
    }
    f[5 + n] = (unsigned char)(0x100 - sum);
    f[6 + n] = 0x00;
    if (!serialWrite(h, f, 7 + n))
        return -2;
    uint64_t deadline = now() + timeoutMs;
    // the acknowledgement (00 00 FF 00 FF 00), then the answer's frame
    for (int frames = 0; frames < 2; frames++)
    {
        int c, state = 0;
        while (state < 3)
        {
            if ((c = serialByte(h, deadline)) < 0)
                return c;
            state = (state == 0 && c == 0x00)   ? 1
                    : (state == 1 && c == 0x00) ? 2
                    : (state == 2 && c == 0xFF) ? 3
                                                : (c == 0x00 ? (state == 2 ? 2 : 1) : 0);
        }
        int len = serialByte(h, deadline), lcs = serialByte(h, deadline);
        if (len < 0 || lcs < 0)
            return len < 0 ? len : lcs;
        if (len == 0 && lcs == 0xFF) // the ACK
        {
            serialByte(h, deadline);
            continue;
        }
        if (((len + lcs) & 0xFF) != 0)
            return -1;
        unsigned char data[256];
        for (int i = 0; i < len; i++)
        {
            if ((c = serialByte(h, deadline)) < 0)
                return c;
            data[i] = (unsigned char)c;
        }
        int dcs = serialByte(h, deadline);
        if (dcs < 0)
            return dcs;
        serialByte(h, deadline); // postamble
        unsigned char check = (unsigned char)dcs;
        for (int i = 0; i < len; i++)
            check += data[i];
        if (check != 0) // a byte damaged on the line
        {
            WARN_LOG(NAOMI, "nfc: PN532 frame with a wrong checksum, ignored");
            return -1;
        }
        if (len < 2 || data[0] != 0xD5 || data[1] != (unsigned char)(d[1] + 1))
            return -1;
        int k = len < room ? len : room;
        memcpy(out, data, k);
        return k;
    }
    return -1;
}

static int pn532Start(Port h)
{
    static const unsigned char wake[16] = {0x55, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    serialWrite(h, wake, sizeof(wake));
    unsigned char a[64];
    static const unsigned char sam[] = {0xD4, 0x14, 0x01, 0x14, 0x01};
    if (pn532Command(h, sam, sizeof(sam), a, sizeof(a), 1000) < 2)
        return 0;
    static const unsigned char version[] = {0xD4, 0x02};
    int n = pn532Command(h, version, sizeof(version), a, sizeof(a), 500);
    if (n >= 6)
        NOTICE_LOG(NAOMI, "nfc: PN532 firmware %d.%d (IC %02X)", a[3], a[4], a[2]);
    static const unsigned char retries[] = {0xD4, 0x32, 0x05, 0xFF, 0x01, 0x01}; // one passive activation try per poll
    pn532Command(h, retries, sizeof(retries), a, sizeof(a), 500);
    return 1;
}

static int pn532MifareSector0(Port h, const NfcCard *c, const unsigned char *key, unsigned char type,
                              unsigned char blocks[3][16])
{
    unsigned char cmd[16] = {0xD4, 0x40, 0x01, type, 0x02}, a[64];
    memcpy(cmd + 5, key, 6);
    memcpy(cmd + 11, c->uid + (c->uidLength == 7 ? 3 : 0), 4); // a 7-byte UID: its last 4
    int n = pn532Command(h, cmd, 15, a, sizeof(a), 500);
    if (n < 3 || a[2] != 0x00)
        return 0;
    for (int b = 0; b < 3; b++)
    {
        unsigned char read[5] = {0xD4, 0x40, 0x01, 0x30, (unsigned char)b};
        n = pn532Command(h, read, sizeof(read), a, sizeof(a), 500);
        if (n < 19 || a[2] != 0x00)
            return 0;
        memcpy(blocks[b], a + 3, 16);
    }
    return 1;
}

static void pn532Loop(Port h)
{
    if (!pn532Start(h))
    {
        NOTICE_LOG(NAOMI, "nfc: no PN532 answers on that port");
        return;
    }
    while (!stopping())
    {
        unsigned char a[64];
        static const unsigned char listA[] = {0xD4, 0x4A, 0x01, 0x00};
        int n = pn532Command(h, listA, sizeof(listA), a, sizeof(a), 500);
        if (n == -2)
            return;
        if (n >= 8 && a[2] >= 1)
        {
            // D5 4B nb tg SENS_RES(2) SEL_RES idLength id
            NfcCard c;
            memset(&c, 0, sizeof(c));
            c.type = NFC_CARD_MIFARE;
            int idLength = a[7] < 10 ? a[7] : 10;
            c.uidLength = idLength;
            memcpy(c.uid, a + 8, idLength);
            if (!stillThere(c.uid, c.uidLength) && (a[6] & 0x08))
            {
                const unsigned char *keys[2] = {aimeKey, banaKey};
                for (int k = 0; k < 4 && !c.blocksRead; k++)
                {
                    if (k)
                        pn532Command(h, listA, sizeof(listA), a, sizeof(a), 500); // selected again after a refused key
                    if (pn532MifareSector0(h, &c, keys[k / 2], (unsigned char)(k % 2 ? 0x60 : 0x61), c.blocks))
                    {
                        c.blocksRead = 1;
                        c.banapass = k >= 2;
                    }
                }
                c.sectorFailed = !c.blocksRead;
            }
            publish(&c);
        }
        else
        {
            static const unsigned char listF[] = {0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x00};
            n = pn532Command(h, listF, sizeof(listF), a, sizeof(a), 500);
            if (n == -2)
                return;
            // D5 4B nb tg length 01 IDm(8) PMm(8)
            if (n >= 22 && a[2] >= 1)
            {
                NfcCard c;
                memset(&c, 0, sizeof(c));
                c.type = NFC_CARD_FELICA;
                memcpy(c.idm, a + 6, 8);
                memcpy(c.pmm, a + 14, 8);
                memcpy(c.uid, c.idm, 8);
                c.uidLength = 8;
                publish(&c);
            }
            else
                publish(NULL);
        }
        static const unsigned char release[] = {0xD4, 0x52, 0x00};
        pn532Command(h, release, sizeof(release), a, sizeof(a), 200);
        sleepMs(200);
    }
}

// ---- Sega's Aime reader (and the AIC Pico) ----

static unsigned char segaSeq;

static void segaPut(unsigned char *f, int *n, unsigned char b)
{
    if (b == 0xE0 || b == 0xD0)
    {
        f[(*n)++] = 0xD0;
        b--;
    }
    f[(*n)++] = b;
}

// A request to the NFC part (address 0): the answer's status, its payload in out (*outLength); -1 none, -2 the port lost
static int segaRequest(Port h, unsigned char cmd, const unsigned char *payload, int n, unsigned char *out, int *outLength,
                       uint32_t timeoutMs)
{
    unsigned char raw[64] = {(unsigned char)(5 + n), 0x00, ++segaSeq, cmd, (unsigned char)n}, f[140];
    if (n)
        memcpy(raw + 5, payload, n);
    int fn = 0;
    unsigned char sum = 0;
    f[fn++] = 0xE0;
    for (int i = 0; i < 5 + n; i++)
    {
        sum += raw[i];
        segaPut(f, &fn, raw[i]);
    }
    segaPut(f, &fn, sum);
    if (!serialWrite(h, f, fn))
        return -2;
    uint64_t deadline = now() + timeoutMs;
    for (;;)
    {
        int c;
        while ((c = serialByte(h, deadline)) != 0xE0)
            if (c < 0)
                return c;
        unsigned char a[300];
        int an = 0, escape = 0, length = -1;
        for (;;)
        {
            if ((c = serialByte(h, deadline)) < 0)
                return c;
            if (c == 0xE0) // a new frame
            {
                an = 0, escape = 0, length = -1;
                continue;
            }
            if (c == 0xD0)
            {
                escape = 1;
                continue;
            }
            if (escape)
                c++, escape = 0;
            a[an++] = (unsigned char)c;
            if (an == 1)
                length = c;
            if (length >= 0 && an == length + 1) // the bytes counted, then the sum
                break;
            if (an >= (int)sizeof(a))
                return -1;
        }
        unsigned char check = 0;
        for (int i = 0; i < an - 1; i++)
            check += a[i];
        if (check != a[an - 1]) // a byte damaged on the line
        {
            WARN_LOG(NAOMI, "nfc: Sega reader frame with a wrong checksum, ignored");
            return -1;
        }
        // length addr seq cmd status n payload
        if (an < 7 || a[3] != cmd)
            continue; // another command's answer (an LED's)
        int pn = a[5] < an - 7 ? a[5] : an - 7;
        if (out && outLength)
        {
            int k = pn < *outLength ? pn : *outLength;
            memcpy(out, a + 6, k);
            *outLength = k;
        }
        return a[4];
    }
}

static int allZeros(const unsigned char *b, int n)
{
    for (int i = 0; i < n; i++)
        if (b[i])
            return 0;
    return 1;
}

static int segaMifareSector0(Port h, const NfcCard *c, int bana, unsigned char blocks[3][16])
{
    unsigned char p[8], a[32];
    int an = sizeof(a);
    memcpy(p, c->uid, 4);
    if (segaRequest(h, 0x43, p, 4, a, &an, 300) != 0)
        return 0;
    an = sizeof(a);
    if (segaRequest(h, bana ? 0x54 : 0x50, bana ? banaKey : aimeKey, 6, a, &an, 300) != 0)
        return 0;
    p[4] = 0x02;
    an = sizeof(a);
    if (segaRequest(h, bana ? 0x55 : 0x51, p, 5, a, &an, 300) != 0)
        return 0;
    for (int b = 0; b < 3; b++)
    {
        p[4] = (unsigned char)b;
        an = sizeof(a);
        if (segaRequest(h, 0x52, p, 5, a, &an, 300) != 0 || an != 16)
            return 0;
        memcpy(blocks[b], a, 16);
        if (b == 0 && allZeros(blocks[0], 16)) // the key refused (an AIC Pico answers its reads with zeros)
            return 0;
    }
    return 1;
}

// The LEDs' colour (the Sega reader's LED board, address 8, command 81: red, green, blue; an AIC Pico shows it, and
// stays red until told one): its answer not waited for (a real LED board gives none, an AIC Pico one, skipped by the
// next request as another command's answer)
static bool segaLed(Port h, unsigned rgb)
{
    unsigned char raw[8] = { 8, 0x08, ++segaSeq, 0x81, 3, (unsigned char)(rgb >> 16), (unsigned char)(rgb >> 8), (unsigned char)rgb };
    unsigned char f[20];
    int fn = 0;
    unsigned char sum = 0;
    f[fn++] = 0xE0;
    for (int i = 0; i < 8; i++)
    {
        sum += raw[i];
        segaPut(f, &fn, raw[i]);
    }
    segaPut(f, &fn, sum);
    return serialWrite(h, f, fn) != 0;
}

static void segaLoop(Port h)
{
    unsigned char a[64];
    int an = sizeof(a);
    if (segaRequest(h, 0x62, NULL, 0, a, &an, 1000) < 0)
    {
        NOTICE_LOG(NAOMI, "nfc: no Sega reader answers on that port");
        return;
    }
    an = sizeof(a);
    if (segaRequest(h, 0x32, NULL, 0, a, &an, 500) >= 0)
        NOTICE_LOG(NAOMI, "nfc: %s reader, hardware %.*s", run->mode == NFC_READER_PICO ? "AIC Pico (Sega protocol)" : "Sega", an,
                 (const char *)a);
    // The LEDs: blue waiting, green while a card read is on the reader, red while one whose blocks could not be read is;
    // sent when it changes
    unsigned ledSent = 0xFFFFFFFF, cardColour = 0;
    bool hadCard = false;
    while (!stopping())
    {
        static const unsigned char both = 0x03; // MIFARE and FeliCa
        unsigned led = hadCard ? cardColour : 0x0000FF;
        if (led != ledSent)
        {
            if (!segaLed(h, led))
                return;
            ledSent = led;
        }
        an = sizeof(a);
        if (segaRequest(h, 0x40, &both, 1, a, &an, 300) == -2)
            return;
        an = sizeof(a);
        int status = segaRequest(h, 0x42, NULL, 0, a, &an, 300);
        if (status == -2)
            return;
        // count, then type (10 MIFARE, 20 FeliCa), the ID's length, the ID
        if (status == 0 && an >= 3 && a[0] >= 1)
        {
            NfcCard c;
            memset(&c, 0, sizeof(c));
            if (a[1] == 0x20 && a[2] >= 16 && an >= 19)
            {
                c.type = NFC_CARD_FELICA;
                memcpy(c.idm, a + 3, 8);
                memcpy(c.pmm, a + 11, 8);
                memcpy(c.uid, c.idm, 8);
                c.uidLength = 8;
            }
            else
            {
                c.type = NFC_CARD_MIFARE;
                c.uidLength = a[2] < 10 && a[2] <= an - 3 ? a[2] : 4;
                memcpy(c.uid, a + 3, c.uidLength);
                if (!stillThere(c.uid, c.uidLength))
                {
                    for (int bana = 0; bana < 2 && !c.blocksRead; bana++)
                    {
                        if (bana && run->mode == NFC_READER_PICO) // the card halted by the refused key: polled again
                        {
                            unsigned char again[64];
                            int againLength = sizeof(again);
                            if (segaRequest(h, 0x42, NULL, 0, again, &againLength, 300) != 0 || againLength < 1 ||
                                again[0] < 1)
                                break;
                        }
                        if (segaMifareSector0(h, &c, bana, c.blocks))
                        {
                            c.blocksRead = 1;
                            c.banapass = bana;
                        }
                    }
                    c.sectorFailed = !c.blocksRead;
                }
                if (!c.blocksRead)
                    memset(c.blocks, 0, sizeof(c.blocks));
            }
            // a card just taken: green read, red not read (its access code made of its ID); blue while it is read again
            if (publish(&c))
            {
                if (!hadCard)
                    cardColour = c.type == NFC_CARD_FELICA || c.blocksRead ? 0x00FF00 : 0xFF0000;
                hadCard = true;
            }
        }
        else
        {
            hadCard = false;
            publish(NULL);
        }
        an = sizeof(a);
        segaRequest(h, 0x41, NULL, 0, a, &an, 300);
        sleepMs(200);
    }
    segaLed(h, 0); // stopped: the LEDs off
}

// ---- AIC Pico: its AIME port found ----

#ifdef _WIN32
// Among the PC's serial ports (SetupAPI, the Ports class): a USB device of vendor CAFF, its interface 5 (MI_05), its
// "AIC Pico AIME Port" (the bus's description) when the interface number says nothing. Its name (COM7) in port
static bool picoFindPort(char *port, int room)
{
    static const GUID ports = {0x4D36E978, 0xE325, 0x11CE, {0xBF, 0xC1, 0x08, 0x00, 0x2B, 0xE1, 0x03, 0x18}}; // GUID_DEVCLASS_PORTS
    static const DEVPROPKEY busDesc = {{0x540B947E, 0x8B40, 0x45BC, {0xA8, 0xA2, 0x6A, 0x0B, 0x89, 0x4C, 0xBD, 0xA2}}, 4}; // DEVPKEY_Device_BusReportedDeviceDesc
    HDEVINFO set = SetupDiGetClassDevsA(&ports, NULL, NULL, DIGCF_PRESENT);
    if (set == INVALID_HANDLE_VALUE)
        return false;
    bool found = false;
    int best = 0;
    SP_DEVINFO_DATA info;
    for (DWORD i = 0; info.cbSize = sizeof(info), SetupDiEnumDeviceInfo(set, i, &info); i++)
    {
        char ids[1024] = {0};
        if (!SetupDiGetDeviceRegistryPropertyA(set, &info, SPDRP_HARDWAREID, NULL, (BYTE *)ids, sizeof(ids) - 2, NULL))
            continue;
        for (char *p = ids; p < ids + sizeof(ids) - 2; p++)
            *p = (char)toupper((unsigned char)*p);
        if (!strstr(ids, "VID_CAFF"))
            continue;
        int score = strstr(ids, "MI_05") ? 1 : 0;
        WCHAR desc[256] = {0};
        DEVPROPTYPE type;
        if (SetupDiGetDevicePropertyW(set, &info, &busDesc, &type, (BYTE *)desc, sizeof(desc) - sizeof(WCHAR), NULL, 0))
        {
            char d[256];
            WideCharToMultiByte(CP_ACP, 0, desc, -1, d, sizeof(d), NULL, NULL);
            if (containsI(d, "AIME"))
                score = 2;
            else if (containsI(d, "CLI"))
                continue; // the Pico's command line, never its reader's port
        }
        if (!score || score <= best)
            continue;
        HKEY key = SetupDiOpenDevRegKey(set, &info, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
        if (key == INVALID_HANDLE_VALUE)
            continue;
        char name[64] = {0};
        DWORD size = sizeof(name) - 1, kind = 0;
        if (RegQueryValueExA(key, "PortName", NULL, &kind, (BYTE *)name, &size) == ERROR_SUCCESS && kind == REG_SZ &&
            strncasecmpPortable(name, "COM", 3) == 0)
        {
            snprintf(port, room, "%s", name);
            found = true;
            best = score;
        }
        RegCloseKey(key);
    }
    SetupDiDestroyDeviceInfoList(set);
    return found;
}
#else
static bool readLine(const char *path, char *out, int room)
{
    out[0] = 0;
    FILE *f = fopen(path, "r");
    if (!f)
        return false;
    bool ok = fgets(out, room, f) != NULL;
    fclose(f);
    size_t n = strlen(out);
    while (n && (out[n - 1] == '\n' || out[n - 1] == '\r' || out[n - 1] == ' '))
        out[--n] = 0;
    return ok;
}

// /sys/class/tty/ttyACM*/device is the USB interface (cdc_acm): its bInterfaceNumber 05 and its "interface" string,
// its device's idVendor caff one directory up. Its name (/dev/ttyACM1) in port
static bool picoFindPort(char *port, int room)
{
    DIR *dir = opendir("/sys/class/tty");
    if (!dir)
        return false;
    bool found = false;
    int best = 0;
    struct dirent *e;
    while ((e = readdir(dir)) != NULL)
    {
        if (strncmp(e->d_name, "ttyACM", 6) != 0)
            continue;
        char path[512], vendor[32], number[32], name[128];
        snprintf(path, sizeof(path), "/sys/class/tty/%s/device/../idVendor", e->d_name);
        if (!readLine(path, vendor, sizeof(vendor)) || strcasecmpPortable(vendor, "caff") != 0)
            continue;
        snprintf(path, sizeof(path), "/sys/class/tty/%s/device/bInterfaceNumber", e->d_name);
        readLine(path, number, sizeof(number));
        int score = strcmp(number, "05") == 0 ? 1 : 0;
        snprintf(path, sizeof(path), "/sys/class/tty/%s/device/interface", e->d_name);
        if (readLine(path, name, sizeof(name)))
        {
            if (containsI(name, "AIME"))
                score = 2;
            else if (containsI(name, "CLI"))
                continue; // the Pico's command line, never its reader's port
        }
        if (!score || score <= best)
            continue;
        snprintf(port, room, "/dev/%s", e->d_name);
        found = true;
        best = score;
    }
    closedir(dir);
    return found;
}
#endif

static int serialThread(void *unused)
{
    (void)unused;
    int told = 0;
    char *device = run->device;
    bool findPico = run->mode == NFC_READER_PICO && !device[0]; // the Pico's port found again at each try
    while (!stopping())
    {
        if (findPico)
        {
            device[0] = 0;
            if (!picoFindPort(device, (int)sizeof(run->device)))
            {
                if (!told++)
                    NOTICE_LOG(NAOMI, "nfc: no AIC Pico plugged in (USB vendor CAFF, its AIME port); looked for again");
                sleepMs(3000);
                continue;
            }
            NOTICE_LOG(NAOMI, "nfc: AIC Pico found, its AIME port %s", device);
        }
        Port h = serialOpen(115200);
        if (h == NO_PORT)
        {
            if (!told++)
                NOTICE_LOG(NAOMI, "nfc: the reader's port \"%s\" cannot be opened (CardReaderDevice: COM5, /dev/ttyUSB0...); "
                         "tried again",
                         device);
            sleepMs(3000);
            continue;
        }
        told = 0;
        if (run->mode == NFC_READER_PN532)
            pn532Loop(h);
        else
            segaLoop(h);
        publish(NULL);
        serialClose(h);
        sleepMs(2000);
    }
    return 0;
}

#endif // NFC_READER_SUPPORTED

// ---------------------------------------------------------------------------------------------------------------------

#ifdef NFC_READER_SUPPORTED
// A reader's thread: the readers before it joined (the same port, the same PC/SC library), then its own read
static void runThread(Run *r)
{
    run = r;
    for (Run *p : r->previous)
    {
        p->thread.join();
        delete p;
    }
    r->previous.clear(); // the card the reader before had seen kept: still on the reader, it keeps its serial
    if (r->mode == NFC_READER_PCSC)
        pcscThread(nullptr);
    else
        serialThread(nullptr);
    r->done = true;
}
#endif

// The reader running asked to stop, without waiting for it (it is joined later)
static void retireCurrent()
{
    if (current != nullptr)
    {
        current->stop = true;
        retiring.push_back(current);
        current = nullptr;
    }
    currentMode = NFC_READER_EMULATED;
}

void nfcReaderStop()
{
    started = false;
    bool wasRunning = current != nullptr;
    retireCurrent();
    for (Run *r : retiring)
    {
        r->stop = true;
        r->thread.join(); // its loops see stop within a second; it joins the readers before it first
        delete r;
    }
    retiring.clear();
    std::lock_guard<std::mutex> guard(lock);
    present = false;
    leftAt = 0;
    if (wasRunning)
        NOTICE_LOG(NAOMI, "nfc: real card reader stopped");
}

NfcReaderMode nfcReaderUpdate()
{
    // the readers asked to stop that have: joined at once
    for (auto it = retiring.begin(); it != retiring.end();)
        if ((*it)->done)
        {
            (*it)->thread.join();
            delete *it;
            it = retiring.erase(it);
        }
        else
            ++it;
    const std::string wantMode = config::CardReader;
    const std::string wantDevice = config::CardReaderDevice;
    if (started && wantMode == startedMode && wantDevice == startedDevice)
        return currentMode;
    // the first time, or the options changed (the settings, another game's): the reader started again with them. The
    // one before is only asked to stop: the emulator doesn't wait for it, the new reader's thread does
    retireCurrent();
    started = true;
    startedMode = wantMode;
    startedDevice = wantDevice;
    NfcReaderMode m = (NfcReaderMode)parseMode(wantMode);
#ifdef NFC_READER_SUPPORTED
    if (m != NFC_READER_EMULATED)
    {
        static const char *const names[] = {"EMULATED", "PCSC", "PN532", "SEGA", "PICO"};
        Run *r = new Run();
        r->mode = m;
        snprintf(r->device, sizeof(r->device), "%s", wantDevice.c_str());
        r->previous.swap(retiring);
        NOTICE_LOG(NAOMI, "nfc: real card reader, CardReader = %s, CardReaderDevice = \"%s\"", names[m], r->device);
        r->thread = std::thread(runThread, r);
        current = r;
        currentMode = m;
    }
#else
    (void)m;
#endif
    return currentMode;
}

bool nfcReaderCard(NfcCard *card)
{
    if (current == nullptr)
        return false;
    std::lock_guard<std::mutex> guard(lock);
    cardExpire();
    bool here = present;
    if (here && card)
        *card = kept;
    return here;
}

} // namespace nfc
