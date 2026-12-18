// 802.15.4 MAC parse: Zigbee beacons, Thread IPHC, the Matter port hint,
// and the FCS. The C hooks are the strong definitions below, so a weak
// default in the scanner cannot hide a missed call.
#include "ieee802154_scanner.h"
#include "test_util.h"
#include <cstring>

using namespace Ieee802154;

static int g_nets = 0, g_thread = 0, g_matterHooks = 0;
static int g_ot = 0, g_matterC = 0;
static uint16_t g_lastPan = 0;
static Kind g_lastKind = Kind::Invalid;

extern "C" {
void sqw_ot_plat_receive(const uint8_t*, uint16_t, int8_t, uint8_t) { g_ot++; }
void sqw_matter_receive(const uint8_t*, uint16_t, int8_t, uint8_t) { g_matterC++; }
}

static void onNet(const Network& n, void*) { g_nets++; g_lastPan = n.panId; g_lastKind = n.kind; }
static void onThread(const Parsed&, int8_t, uint8_t, void*) { g_thread++; }
static void onMatter(const Parsed& p, int8_t, uint8_t, void*) { g_matterHooks++; (void)p; }

static void put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

int main() {
    suite("fcs");
    const uint8_t ack[] = { 0x02, 0x00, 0x01 };
    ck("ack fcs is 0x81BE", fcs(ack, 3) == 0x81BE);
    uint8_t onAir[5] = { 0x02, 0x00, 0x01, 0xBE, 0x81 };
    ck("fcs checks little-endian", fcsOk(onAir, 5));
    onAir[0] ^= 0x01;
    ck("a flipped bit fails", !fcsOk(onAir, 5));

    suite("mac header");
    Parsed p;
    ck("empty is invalid", !parse(0, 0, false, p) && !parse(ack, 1, false, p));
    ck("ack", parse(ack, 3, false, p) && p.kind == Kind::Ack && p.seq == 1 && p.frameType == 2);
    onAir[0] = 0x02;
    ck("ack with a good fcs", parse(onAir, 5, true, p) && p.kind == Kind::Ack);
    onAir[4] ^= 0xFF;
    ck("ack with a bad fcs is dropped", !parse(onAir, 5, true, p));

    // Beacon, source short, PAN 0x1234, short 0xABCD. One pending short
    // address sits in front of a Zigbee beacon payload.
    uint8_t beacon[64];
    memset(beacon, 0, sizeof beacon);
    put16(beacon, 0x8000);
    beacon[2] = 0x22;
    put16(beacon + 3, 0x1234);
    put16(beacon + 5, 0xABCD);
    put16(beacon + 7, 0x0F4F);          // superframe
    beacon[9] = 0x00;                   // no GTS
    beacon[10] = 0x01;                  // one pending short
    put16(beacon + 11, 0x8899);
    uint8_t* z = beacon + 13;
    z[0] = 0x00;
    z[1] = 0x21;                        // profile 1, nwk version 2
    z[2] = 0x8C;                        // router + depth 1 + end device
    for (int i = 0; i < 8; i++) z[3 + i] = (uint8_t)(i + 1);
    z[11] = z[12] = z[13] = 0;
    z[14] = 0x01;
    const uint16_t beaconLen = (uint16_t)(13 + 15);
    ck("zigbee beacon parses", parse(beacon, beaconLen, false, p) && p.kind == Kind::ZigbeeBeacon);
    ck("beacon addresses", p.seq == 0x22 && p.src.hasPan && p.src.pan == 0x1234 && p.src.mode == 2 && p.src.shortAddr == 0xABCD && p.dest.mode == 0);
    ck("superframe and zigbee fields",
       p.superframe == 0x0F4F && p.zigbee && p.stackProfile == 1 && p.nwkVersion == 2 &&
       p.routerCapacity && p.endDeviceCapacity && p.deviceDepth == 1 &&
       p.extPan[0] == 1 && p.extPan[7] == 8);

    // Version 2, both extended, PAN compression: destination PAN only.
    uint8_t ext[2 + 1 + 2 + 8 + 8];
    put16(ext, 0xEC41);
    ext[2] = 0x09;
    put16(ext + 3, 0x55AA);
    for (int i = 0; i < 8; i++) ext[5 + i] = (uint8_t)(i + 1);
    for (int i = 0; i < 8; i++) ext[13 + i] = (uint8_t)(i + 9);
    ck("version-2 extended", parse(ext, sizeof ext, false, p) && p.version == 2 && p.panCompress && p.kind == Kind::Data);
    ck("dest pan present, source pan omitted",
       p.dest.hasPan && p.dest.pan == 0x55AA && p.dest.mode == 3 && !p.src.hasPan && p.src.mode == 3 &&
       p.dest.ext[0] == 1 && p.dest.ext[7] == 8 && p.src.ext[0] == 9 && p.src.ext[7] == 16 && p.seq == 9);

    // Sequence number suppressed (bit 8), version 2, destination short.
    uint8_t nos[6];
    put16(nos, 0x2901); // data, dest short, version 2, sequence suppressed
    put16(nos + 2, 0x1234);
    put16(nos + 4, 0x5678);
    ck("suppressed sequence", parse(nos, sizeof nos, false, p) && p.seqSuppressed && p.seq == 0 && p.dest.shortAddr == 0x5678 && p.dest.pan == 0x1234);

    // Secured data: the ciphertext starts with 0x00 and must NOT become a Zigbee beacon.
    uint8_t sec[2 + 1 + 2 + 2 + 2 + 1 + 4 + 1 + 4];
    memset(sec, 0, sizeof sec);
    put16(sec, 0x8849); // data, security, PAN compression, both short
    sec[2] = 0x01;
    put16(sec + 3, 0x1234);
    put16(sec + 5, 0x0000);
    put16(sec + 7, 0x0001);
    sec[9] = 0x0D;
    sec[10] = 1; sec[11] = 2; sec[12] = 3; sec[13] = 4;
    sec[14] = 0x07;
    sec[15] = 0x00; sec[16] = 0xAA;
    ck("secured stays secured", parse(sec, sizeof sec, false, p) && p.kind == Kind::Secured && p.security && p.secLevel == 5 && p.keyMode == 1);
    ck("ciphertext is not a zigbee beacon", !p.zigbee && p.payloadLen == 4 && p.payloadOff == 15);

    // Version-0 data, PAN compressed, IPHC fully elided: Thread, no port.
    uint8_t thr[2 + 1 + 2 + 2 + 2 + 2];
    put16(thr, 0x8841); // data, PAN compression, both short
    thr[2] = 0x01;
    put16(thr + 3, 0x1234);
    put16(thr + 5, 0x0000);
    put16(thr + 7, 0x0002);
    thr[9] = 0x7F; thr[10] = 0x33;
    ck("iphc is thread", parse(thr, sizeof thr, false, p) && p.kind == Kind::Thread && p.iphc && !p.hasUdpDest);

    // Same header, uncompressed UDP to port 5540.
    uint8_t mat[11 + 2 + 1 + 1 + 16 + 16 + 4];
    memset(mat, 0, sizeof mat);
    put16(mat, 0x8841);
    mat[2] = 0x01;
    put16(mat + 3, 0x1234);
    put16(mat + 5, 0x0000);
    put16(mat + 7, 0x0002);
    uint8_t* ip = mat + 9;
    ip[0] = 0x78; ip[1] = 0x00; ip[2] = 17; ip[3] = 64;
    ip[4] = 0x20; ip[20] = 0x30;
    ip[36] = 0xF0; ip[37] = 0x0B; ip[38] = 0x15; ip[39] = 0xA4;
    ck("inline udp 5540 is matter", parse(mat, 9 + 40, false, p) && p.kind == Kind::Matter && p.hasUdpDest && p.udpDest == kMatterPort);

    // Same IPHC with the MLE port is Thread, not Matter.
    ip[38] = 0x4D; ip[39] = 0x4C;
    ck("mle port stays thread", parse(mat, 9 + 40, false, p) && p.kind == Kind::Thread && p.udpDest == 19788);

    uint8_t zd[11];
    memcpy(zd, thr, 9);
    zd[9] = 0x08; zd[10] = 0x02;
    ck("version-0 data without 6lowpan is zigbee", parse(zd, 11, false, p) && p.kind == Kind::ZigbeeData && !p.iphc);

    uint8_t cmd[4] = { 0x03, 0x00, 0x01, 0x01 };
    ck("mac command", parse(cmd, 4, false, p) && p.kind == Kind::Command && p.payloadLen == 1);

    // A destination-short frame that ends before the address.
    uint8_t cut[3];
    put16(cut, 0x0801); // data, destination short, and then the address is missing
    cut[2] = 0x01;
    ck("truncated address fails", !parse(cut, 3, false, p));

    suite("scanner");
    clearNetworks();
    Hooks h = { onNet, onThread, onMatter, 0 };
    setHooks(h);
    g_nets = g_thread = g_matterHooks = g_ot = g_matterC = 0;
    ck("beacon is remembered", ingest(beacon, beaconLen, -40, 15, 1000, false));
    ck("one zigbee network", networkCount() == 1 && networkAt(0)->panId == 0x1234 && networkAt(0)->channel == 15 &&
       networkAt(0)->hasExt && networkAt(0)->extPan[0] == 1 && networkAt(0)->kind == Kind::ZigbeeBeacon && networkAt(0)->hits == 1);
    ck("hook saw it", g_nets == 1 && g_lastPan == 0x1234 && g_lastKind == Kind::ZigbeeBeacon && g_ot == 0);
    ingest(beacon, beaconLen, -42, 15, 2000, false);
    ck("a repeat increments hits", networkAt(0)->hits == 2 && networkAt(0)->rssi == -42 && networkCount() == 1);
    ck("thread notifies openthread", ingest(thr, sizeof thr, -60, 20, 3000, false) && g_ot == 1 && g_thread == 1 && g_matterC == 0);
    ip[38] = 0x15; ip[39] = 0xA4;
    ck("matter notifies both hooks", ingest(mat, 9 + 40, -55, 20, 4000, false) && g_ot == 2 && g_matterC == 1 && g_matterHooks == 1);
    ck("ack is not a network", ingest(ack, 3, -20, 11, 5000, false) && networkCount() == 3);
    // zigbee + thread + matter = 3. Ack not stored.
    ck("driver is not linked on the host", !driverPresent() && !radioStart() && !radioOn() && radioChannel() == 0);
    ck("begin still succeeds", begin());

    return report();
}
