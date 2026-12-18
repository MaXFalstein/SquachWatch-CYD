// SquachWatch-CYD — MSPM0L1306 supervisor telemetry.
//
// The MSPM0L1306 owns the TI BQ27Z846 fuel gauge (SMBus). This P4 does
// not talk to the gauge. It talks to the supervisor, over UART or I2C,
// in the frame below. The decoder is pure arithmetic so the host tests
// can feed it bytes; the UART and I2C live in signature27_port.cpp.
//
// Frame, little-endian CRC:
//   0      SOF   0xA5
//   1      VER   0x01
//   2      LEN   payload length, 0..32
//   3      TYPE
//   4      SEQ   wraps, echoed by a reply
//   5      PAYLOAD[LEN]
//   5+LEN  CRC16-CCITT-FALSE over bytes [1, 5+LEN), low byte first
//
// SOF is not in the CRC so a resync can hunt for 0xA5 without it
// changing the check. VER is in the CRC so a future layout cannot be
// mistaken for this one.
//
// TYPE
//   0x01  REQ     P4 -> supervisor, LEN 0. "Send a gauge sample."
//   0x10  GAUGE   supervisor -> P4, LEN 11. The sample below.
//   0x7F  NAK     either way, LEN 1, the byte is a reason.
//
// GAUGE payload, what the supervisor read off the BQ27Z846 and converted:
//   0      soc          0..100, or 255 if the gauge did not give one
//   1..2   voltage_mV   unsigned, gauge Voltage() command 0x08
//   3..4   current_mA   signed, gauge Current() 0x0C; charge is positive
//   5..6   decideg_C    signed, 0.1 C. Gauge Temperature() 0x06 is 0.1 K;
//                       the supervisor subtracts 2731 before it sends.
//   7..8   gauge_status raw BatteryStatus() 0x0A, not interpreted here
//   9      flags        bit0 charging, bit1 fault, bit2 full,
//                       bit3 discharging, bit4 cell present, bit5 soc valid
//   10     fault        0 none, otherwise a supervisor fault code
//
// Those command numbers are the bq27z746/bq27z846 family's standard
// commands. Confirm them against the TRM for the exact gauge on the
// board before the supervisor firmware is frozen. This decoder only
// checks the frame.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace MspM0 {

static const uint8_t SOF       = 0xA5;
static const uint8_t VER       = 0x01;
static const uint8_t TYPE_REQ  = 0x01;
static const uint8_t TYPE_GAUGE = 0x10;
static const uint8_t TYPE_NAK  = 0x7F;
static const uint8_t GAUGE_LEN = 11;
static const uint8_t PAY_MAX   = 32;
static const uint8_t FRAME_MAX = 7 + PAY_MAX;   // SOF..CRC

static const uint8_t F_CHARGING  = 1u << 0;
static const uint8_t F_FAULT     = 1u << 1;
static const uint8_t F_FULL      = 1u << 2;
static const uint8_t F_DISCHARGE = 1u << 3;
static const uint8_t F_PRESENT   = 1u << 4;
static const uint8_t F_SOC_VALID = 1u << 5;

struct Gauge {
    uint8_t  soc;           // 0..100, or 255
    uint16_t mv;
    int16_t  ma;
    int16_t  decidegC;
    uint16_t gaugeStatus;
    uint8_t  flags;
    uint8_t  fault;
};

// Bytes of a frame, or 0 if it does not fit. payload may be null when len is 0.
size_t encode(uint8_t* dst, size_t cap, uint8_t type, uint8_t seq,
              const uint8_t* payload, uint8_t len);
size_t encodeGauge(uint8_t* dst, size_t cap, uint8_t seq, const Gauge& g);
size_t encodeReq(uint8_t* dst, size_t cap, uint8_t seq);

// True when the buffer is one well-formed frame. On a GAUGE frame, `g` is
// filled (pass null to ignore the payload). `type` and `seq` may be null.
bool decode(const uint8_t* frame, size_t n, uint8_t* type, uint8_t* seq, Gauge* g);

// Byte at a time, the way a UART delivers them. feed() returns true when
// `frame` now holds one CRC-good frame (frameLen set). A bad CRC or a
// length that cannot be a frame drops the hunt back to SOF.
class Parser {
public:
    bool feed(uint8_t b);
    const uint8_t* frame() const { return _buf; }
    size_t frameLen() const { return _len; }
    void reset() { _have = 0; _len = 0; }
private:
    uint8_t _buf[FRAME_MAX];
    uint8_t _have = 0;
    uint8_t _len = 0;     // total frame length once the header is in
};

// "81% 4.12V +37mA", "FAULT 81%", or "NO GAUGE". Fits a 24-byte settings cell
// for the readings a 1S pack actually produces.
int formatLine(char* out, size_t n, const Gauge* g, bool fresh);

}  // namespace MspM0
