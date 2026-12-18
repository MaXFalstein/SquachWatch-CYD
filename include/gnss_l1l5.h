// SquachWatch-CYD — dual-band L1+L5 GNSS, behind -DGNSS_DUAL_BAND_L1_L5=1.
//
// The MIA-M10Q path in gnss.h stays the one every shipping board builds. This
// file is the extra receiver class: GPS L1C/A+L5, Galileo E1+E5a, BeiDou
// B1+B2a, from NMEA 4.11 GSV signal IDs and from UBX-NAV-PVT / UBX-NAV-SIG.
// With the flag off, the calls gnss.cpp makes are empty inlines, so a sentence
// parses exactly as it did.
//
// Profiles write a u-blox CFG-VALSET (F9, M10-L5 / F10, ZED-X20P) or the
// Quectel LC29H PAIR/PQTM sentences. The bytes are the same shape on UART and
// on a u-blox DDC I2C port; the bus only picks which UBX-NAV message-rate keys
// are included. Nothing here opens a UART or an I2C bus.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace GnssL1L5 {

enum Band : uint8_t {
    BAND_L1 = 1,
    BAND_L5 = 2,
};

enum Constellation : uint8_t {
    CON_GPS  = 1,
    CON_GAL  = 2,
    CON_BDS  = 4,
    CON_GLO  = 8,
    CON_QZSS = 16,
};

enum class Profile : uint8_t {
    UbloxF9       = 0,  // L1 + L2/E5b, and a separate L5 frame a non-L5 F9 can NAK
    UbloxM10L5    = 1,  // L1+L5 class: F10, M10-L5, and the same keys on a module that has them
    UbloxZedx20p  = 2,  // ZED-X20P: the L1+L5 set plus the F9 L2/E5b keys; E6 stays at the module default
    QuectelLc29h  = 3,  // PAIR066 / PAIR062 and the PQTM constellation sentence
};

enum class Bus : uint8_t {
    Uart = 0,  // UBX-NAV rates on UART1
    I2c  = 1,  // the same payload, rates on the DDC (I2C) port
    Spi  = 2,  // rates on the SPI port
};

// What the newest GSV cycles and the newest NAV-SIG agreed on. Named counts
// are signal observations with a C/N0 (I and Q each count when the receiver
// emits both), not unique satellites. `bands` is which of L1 and L5 those
// observations used.
struct Signals {
    uint8_t  gpsL1 = 0, gpsL5 = 0;
    uint8_t  galE1 = 0, galE5a = 0;
    uint8_t  bdsB1 = 0, bdsB2a = 0;
    uint8_t  bands = 0;
    uint8_t  constellations = 0;
    uint8_t  nmeaQuality = 0;   // GGA quality, 0 when no GGA has arrived
    uint8_t  ubxFix = 0;        // NAV-PVT fixType, 0 when no PVT has arrived
    uint8_t  used = 0;
    bool     gnssFixOk = false;
    bool     diffSoln = false;
    uint8_t  carrSoln = 0;      // 0 none, 1 float, 2 fixed
    bool     dualFreqIono = false;
    uint32_t hAccMm = 0;
};

#if defined(GNSS_DUAL_BAND_L1_L5)

#ifndef GNSS_L1L5_PROFILE
#define GNSS_L1L5_PROFILE 1
#endif

// NMEA 4.11 signal id (one or two hex digits), or -1.
int hexSignal(const char* s);

// One byte off the same UART as NMEA. True when this byte belonged to a UBX
// frame (the caller must not also treat it as NMEA). A 0xB5 that is not the
// start of a frame returns false for the following byte so a '$' still starts
// a sentence.
bool feedByte(uint8_t b, uint32_t nowMs);

// One GSV sentence. `talker` is the five-character message id ("GPGSV").
// `sig` is the trailing signal id, or -1 when the sentence has none.
// `heardMsg` is how many satellites in this sentence had an SNR.
void noteNmeaGsv(const char* talker, int sig, uint8_t heardMsg, uint8_t inView,
                 int msgNum, int msgTotal);
void noteNmeaQuality(int quality, int used);

// Busiest committed GSV signal of this talker (max in-view, max heard), so a
// satellite tracked on L1 and L5 is not counted twice in Gnss::sky(). False
// when this talker has no signal-id cycles yet.
bool talkerSky(const char* talker, uint8_t& view, uint8_t& heard);

void reset();
const Signals& signals();

// "" or " L1" / " L5" / " L1+L5", for the short status line.
const char* bandTag();
// "none", or "L1+L5 3D GPS+GAL+BDS". Fits in 48 bytes.
void format(char* buf, size_t n);
// CSV columns: ,fix,bands,constellations,ggaQuality,hAccMm,dualFreqIono
int logColumns(char* buf, size_t n);

const char* profileName(Profile p);
// Writes the profile for `bus` into `out`. 0 when it does not fit or the
// profile is not one of the four. RAM layer only: a power cycle drops it, and
// the host sends it again once a sentence has proved the baud.
size_t config(Profile p, Bus bus, uint8_t* out, size_t cap);

uint32_t ubxOk();
uint32_t ubxBad();

#else

inline int hexSignal(const char*) { return -1; }
inline bool feedByte(uint8_t, uint32_t) { return false; }
inline void noteNmeaGsv(const char*, int, uint8_t, uint8_t, int, int) {}
inline void noteNmeaQuality(int, int) {}
inline bool talkerSky(const char*, uint8_t&, uint8_t&) { return false; }
inline void reset() {}
inline const char* bandTag() { return ""; }

#endif

}  // namespace GnssL1L5
