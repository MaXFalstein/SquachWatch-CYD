// SquachWatch-CYD — 802.15.4 frame parser and a Thread/Zigbee scanner.
//
// The ESP32-C5 (and the C6) can hear IEEE 802.15.4 on 2.4 GHz channels
// 11-26. Zigbee beacons and Thread's 6LoWPAN sit on that PHY. This file
// parses the MAC header and classifies what it can see without a stack:
// a Zigbee beacon, a Zigbee data frame, a Thread IPHC frame, and the
// special case of an uncompressed UDP datagram to Matter's port 5540.
//
// Encrypted frames (the normal case on a live Thread network) stay
// "secured". The parser does not have the keys and does not pretend to.
// Compressed 6LoWPAN UDP (NHC) is reported as Thread and not as Matter;
// the port is only read when the next header is carried inline.
//
// OpenThread and ESP-Matter are not linked. Two C hooks are the seam,
// compiled only with -DENABLE_IEEE802154=1:
//   sqw_ot_plat_receive()     — from otPlatRadioReceiveDone, or overridden
//   sqw_matter_receive()      — the Matter hint, same idea
// Either stack calls Ieee802154::ingest() with the PSDU it already has.
// The C5 radio driver, when the IDF header is in the build, listens only
// after radioStart(); it is not started from boot, because the 802.15.4
// radio is the same 2.4 GHz front end the Wi-Fi sniffer is using.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace Ieee802154 {

static const uint8_t kNets = 16;
static const uint16_t kMatterPort = 5540;

enum class Kind : uint8_t {
    Invalid = 0,
    Ack,
    Beacon,
    ZigbeeBeacon,
    Data,
    ZigbeeData,
    Thread,
    Matter,
    Command,
    Secured
};

struct Addr {
    uint8_t  mode; // 0 none, 2 short, 3 extended
    bool     hasPan;
    uint16_t pan;
    uint16_t shortAddr;
    uint8_t  ext[8]; // on-air order
};

struct Parsed {
    Kind     kind;
    uint8_t  frameType;
    uint8_t  version;
    bool     security;
    bool     ackReq;
    bool     panCompress;
    bool     seqSuppressed;
    uint8_t  seq;
    Addr     dest;
    Addr     src;
    uint16_t payloadOff;
    uint16_t payloadLen;
    uint16_t superframe;
    bool     zigbee;
    uint8_t  stackProfile;
    uint8_t  nwkVersion;
    uint8_t  extPan[8];
    bool     routerCapacity;
    bool     endDeviceCapacity;
    uint8_t  deviceDepth;
    uint8_t  secLevel;
    uint8_t  keyMode;
    bool     iphc;
    bool     hasUdpDest;
    uint16_t udpDest;
};

struct Network {
    uint16_t panId;
    uint8_t  extPan[8];
    bool     hasExt;
    uint8_t  channel;
    int8_t   rssi;
    Kind     kind;
    uint16_t hits;
    uint32_t lastMs;
};

struct Hooks {
    void (*onNetwork)(const Network& net, void* user);
    void (*onThread)(const Parsed& frame, int8_t rssi, uint8_t channel, void* user);
    void (*onMatter)(const Parsed& frame, int8_t rssi, uint8_t channel, void* user);
    void* user;
};

// CRC-16 of the MAC without the FCS, the 802.15.4 residue (poly 0x1021,
// init 0, xorout 0xFFFF). fcsOk() reads the FCS as little-endian.
uint16_t fcs(const uint8_t* mac, uint16_t len);
bool     fcsOk(const uint8_t* frame, uint16_t len);

// fcsPresent: the last two bytes are the FCS and are not part of the MAC.
// The ESP-IDF receive callback has already removed the FCS (it writes RSSI
// and LQI there); pass false for those and for a buffer you already trimmed.
bool parse(const uint8_t* frame, uint16_t len, bool fcsPresent, Parsed& out);

void setHooks(const Hooks& hooks);
void clearNetworks();
// lqi is forwarded to the OpenThread C hook. It does not affect classification.
bool ingest(const uint8_t* frame, uint16_t len, int8_t rssi, uint8_t channel,
            uint32_t nowMs, bool fcsPresent, uint8_t lqi = 0);
uint8_t        networkCount();
const Network* networkAt(uint8_t index);

bool        begin();
void        poll(uint32_t nowMs);
bool        radioStart(); // false when this build has no 802.15.4 driver
void        radioStop();
bool        radioOn();
bool        driverPresent();
uint8_t     radioChannel(); // 11-26 while the radio is on, else 0

}  // namespace Ieee802154

// Defined in src/ieee802154_scanner.cpp when ENABLE_IEEE802154=1, as weak
// symbols. A platform file (OpenThread's otPlatRadioReceiveDone, or the
// ESP-Matter 802.15.4 glue) that defines either one is the one that runs.
// The PSDU has no FCS. Declared here only as a comment so a strong
// definition in another translation unit is not turned into a weak one by
// seeing this header first:
//   void sqw_ot_plat_receive(const uint8_t* psdu, uint16_t len, int8_t rssi, uint8_t lqi);
//   void sqw_matter_receive(const uint8_t* psdu, uint16_t len, int8_t rssi, uint8_t channel);
