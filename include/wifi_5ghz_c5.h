// SquachWatch-CYD — 5 GHz channel tables and an ESP32-C5 companion radio.
//
// The ESP32-C5 is the one chip in this tree with a 5 GHz radio. Boards that
// are a C5 already hop it from detection.cpp (SQW_WIFI_5G): a short slice
// after each 2.4 GHz sweep, on whatever channels the driver's country list
// accepted. This file is the other half, kept in its own translation unit so
// it can land beside that code without editing the sweep.
//
// Three pieces, all usable from a host test with no radio:
//   - the 20 MHz channel catalog (UNII-1, UNII-2, UNII-2e, UNII-3) and the
//     regulatory sets a sniffer is willing to tune (world, FCC, ETSI, ETSI
//     with the 5725 MHz SRD channels, Japan)
//   - the same slice planner detection.cpp uses, so the policy can be
//     checked on a desk instead of only on a board
//   - a framed byte pipe (UART, SPI, or an SDIO/ESP-Hosted pipe) for a
//     second chip that is the C5 and a host that is not
//
// Nothing here transmits. Tuning a channel only moves the receiver. The
// device side is compiled in with -DWIFI_5GHZ_ESP32_C5=1. Without that flag
// the tables, the planner and the frame codec still build; the UART/SPI
// drivers and the esp_wifi calls do not run.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace Wifi5C5 {

enum class Unii : uint8_t { U1 = 1, U2 = 2, U2e = 3, U3 = 4 };

// World and ETSI are the intersection a portable sniffer can tune without
// picking a country first: 36-64 and 100-140. Channel 144 sits on the
// 5725 MHz edge (Japan W56 and FCC allow it, strict ETSI does not). ETSI
// SRD adds 149-165. FCC adds those plus 169, 173 and 177.
enum class Domain : uint8_t {
    World = 0,
    Fcc,
    Etsi,
    EtsiSrd,
    Japan,
    Count
};

enum class Transport : uint8_t { Off = 0, Uart = 1, Spi = 2, Sdio = 3 };

enum class Cmd : uint8_t {
    Hello = 1,
    Sniff = 2,
    SetChannel = 3,
    Hop = 4,
    IeeeOn = 5,
    Ack = 6,
    Sighting = 7,
    Stats = 8,
    IeeeFrame = 9
};

static const uint8_t  kCatalog    = 28;
static const uint16_t kSliceMs    = 1500;
static const uint16_t kBusyMs     = 250;
static const uint16_t kQuietMs    = 150;
static const uint8_t  kPayloadMax = 160;
static const uint8_t  kWireMax    = 7 + kPayloadMax; // magic, ver, cmd, len, crc

struct ChanInfo {
    uint8_t  channel;     // 36 .. 177
    uint16_t freqMhz;     // center
    uint8_t  unii;        // Unii
    uint8_t  dfs;         // 1 on UNII-2 and UNII-2e
    uint8_t  twentyOnly;  // 1 where there is no 40 MHz pair (165 and up)
    uint8_t  idfBit;      // driver's wifi_5g_channel_bit, 1 .. 28
};

struct TransportPins {
    int8_t   tx, rx;
    int8_t   sck, miso, mosi, cs;
    int8_t   sdioClk, sdioCmd, sdioD0, sdioD1, sdioD2, sdioD3, sdioRst;
    uint32_t baud;
};

// A non-blocking byte pipe. read returns how many bytes were copied (0 when
// none are waiting). write returns how many were accepted. user is ours.
struct BytePipe {
    int  (*read)(uint8_t* dst, int cap, void* user);
    int  (*write)(const uint8_t* src, int n, void* user);
    void* user;
};

struct Msg {
    uint8_t cmd;
    uint8_t len;
    uint8_t payload[kPayloadMax];
};

const ChanInfo* catalog();
const ChanInfo* find(uint8_t channel);
uint8_t         channelForBit(uint8_t idfBit); // 0 if the bit is not 1..28
bool            channelAllowed(Domain d, uint8_t channel);
uint8_t         allowedCount(Domain d);
uint8_t         fillAllowed(Domain d, uint8_t* out, uint8_t cap);
const char*     domainName(Domain d);
const char*     uniiName(uint8_t unii);

// The slice after one 2.4 GHz sweep. Busy channels (a non-zero smoothed
// rate) are visited every slice, in channel-bit order, until 1.5 s is
// spent. Two silent channels are added in rotation so a new access point
// shows up within a few sweeps. A silent look is 150 ms, a busy one 250 ms,
// and 150 ms still covers a beacon interval (~102 ms).
class HopPlan {
public:
    HopPlan();
    void     setDomain(Domain d);
    Domain   domain() const { return _domain; }
    void     setRadioBit(uint8_t idfBit, bool accepted);
    void     noteVisit(uint8_t channel, uint16_t frames, uint32_t spentMs, uint16_t dwellMs);
    uint16_t rate16(uint8_t channel) const; // frames/s x16, 0 if unknown
    uint8_t  buildSlice();                  // channels in _slice, length returned
    uint8_t  sliceLen() const { return _len; }
    uint8_t  sliceAt(uint8_t i) const;
    uint16_t dwellAt(uint8_t i) const;
    uint8_t  current() const;
    uint16_t dwellMs() const;
    bool     advance(); // false once the slice has been consumed
private:
    bool     bitOk(uint8_t idfBit) const;
    Domain   _domain;
    uint8_t  _radio[29];
    uint16_t _rate[29];
    uint8_t  _slice[29];
    uint8_t  _len, _pos, _next;
};

// Wire: A5 5A | ver=1 | cmd | len | payload | crc16-ccitt (init 0xFFFF) over
// ver..payload, little-endian. The magic is not part of the CRC.
class FrameCodec {
public:
    static uint16_t crc16(const uint8_t* p, unsigned n);
    static unsigned encode(uint8_t cmd, const uint8_t* payload, uint8_t n,
                           uint8_t* out, unsigned cap);
    void reset();
    bool feed(uint8_t b, Msg& out); // true when out holds one good frame
private:
    uint8_t  _st;
    uint8_t  _cmd, _len, _got;
    uint8_t  _pay[kPayloadMax];
    uint8_t  _crc0;
};

// Called from DetectionEngine when WIFI_5GHZ_ESP32_C5 is set. begin() does
// not touch a pin and does not retune: on a SquachWatch C5 image the
// detector already owns the hop. startTransport() is what attaches a host.
bool       begin();
void       poll(uint32_t nowMs);
bool       startTransport(Transport kind, const TransportPins& pins);
void       attachPipe(const BytePipe* pipe); // null detaches; does not start a UART
Transport  transport();
bool       transportReady();
const char* roleName(); // "local" on the C5, "host" on anything else
Domain     domain();
void       setDomain(Domain d);
uint8_t    tunedChannel();
bool       sniffing();
// Asks the local radio which of the domain's channels it will tune. 0 on a
// chip with no 5 GHz radio, or when this image's detector owns the hop and
// the caller did not pass force.
uint8_t    probeLocal(uint8_t* accepted, uint8_t cap, bool force);

}  // namespace Wifi5C5
