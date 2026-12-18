// 802.15.4 MAC parser, Zigbee/Thread/Matter classification, and the
// optional C5 radio. The radio is not enabled at boot: see radioStart().
#include "ieee802154_scanner.h"
#include <string.h>

#if ENABLE_IEEE802154 && defined(ARDUINO) && defined(CONFIG_IDF_TARGET_ESP32C5)
#  if __has_include(<esp_ieee802154.h>)
#    include <esp_ieee802154.h>
#    define SQW_IEEE802154_DRV 1
#  endif
#endif
#ifndef SQW_IEEE802154_DRV
#define SQW_IEEE802154_DRV 0
#endif

#if ENABLE_IEEE802154
extern "C" {
__attribute__((weak)) void sqw_ot_plat_receive(const uint8_t* psdu, uint16_t len, int8_t rssi, uint8_t lqi) {
    (void)psdu; (void)len; (void)rssi; (void)lqi;
}
__attribute__((weak)) void sqw_matter_receive(const uint8_t* psdu, uint16_t len, int8_t rssi, uint8_t channel) {
    (void)psdu; (void)len; (void)rssi; (void)channel;
}
}
#endif

#if SQW_IEEE802154_DRV
#include <Arduino.h>
#endif

namespace Ieee802154 {

static uint16_t rd16(const uint8_t* p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static bool room(uint16_t off, uint16_t n, uint16_t len) {
    return (uint32_t)off + n <= len;
}

uint16_t fcs(const uint8_t* mac, uint16_t len) {
    uint16_t crc = 0;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)mac[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return (uint16_t)(crc ^ 0xFFFF);
}

bool fcsOk(const uint8_t* frame, uint16_t len) {
    if (!frame || len < 3) return false;
    const uint16_t got = rd16(frame + (len - 2));
    return fcs(frame, (uint16_t)(len - 2)) == got;
}

// IEEE 802.15.4-2015 Table 7-2, plus the version 0/1 rule (source PAN is
// omitted when PAN ID compression is set and both addresses are present).
static bool panPresence(uint8_t ver, uint8_t dstMode, uint8_t srcMode, bool comp,
                        bool& dstPan, bool& srcPan) {
    if (dstMode == 1 || srcMode == 1) return false;
    if (dstMode > 3 || srcMode > 3) return false;
    if (ver < 2) {
        dstPan = dstMode != 0;
        srcPan = srcMode != 0 && !comp;
        return true;
    }
    if (dstMode == 0 && srcMode == 0) { dstPan = comp; srcPan = false; return true; }
    if (dstMode == 0) { dstPan = false; srcPan = !comp; return true; }
    if (srcMode == 0) { dstPan = !comp; srcPan = false; return true; }
    dstPan = true;
    srcPan = !comp;
    return true;
}

static bool readAddr(const uint8_t* f, uint16_t len, uint16_t& off, Addr& a) {
    memset(a.ext, 0, sizeof a.ext);
    a.shortAddr = 0;
    if (a.mode == 0) return true;
    const uint8_t n = (a.mode == 2) ? 2 : 8;
    if (!room(off, n, len)) return false;
    if (a.mode == 2) a.shortAddr = rd16(f + off);
    else memcpy(a.ext, f + off, 8);
    off = (uint16_t)(off + n);
    return true;
}

static bool skipSecurity(const uint8_t* f, uint16_t len, uint16_t& off, Parsed& o) {
    if (!room(off, 5, len)) return false;
    const uint8_t sc = f[off++];
    o.secLevel = (uint8_t)(sc & 7);
    o.keyMode = (uint8_t)((sc >> 3) & 3);
    off = (uint16_t)(off + 4); // frame counter
    uint8_t extra = 0;
    if (o.keyMode == 1) extra = 1;
    else if (o.keyMode == 2) extra = 5;
    else if (o.keyMode == 3) extra = 9;
    if (!room(off, extra, len)) return false;
    off = (uint16_t)(off + extra);
    return true;
}

// Header IEs until a termination. A payload IE (type bit set) is left for
// the caller: it is part of the payload from where it starts.
static bool skipHeaderIes(const uint8_t* f, uint16_t len, uint16_t& off) {
    while (room(off, 2, len)) {
        const uint16_t h = rd16(f + off);
        const uint8_t ieLen = (uint8_t)(h & 0x7F);
        const uint8_t id = (uint8_t)((h >> 7) & 0xFF);
        const uint8_t type = (uint8_t)((h >> 15) & 1);
        if (type) return true; // payload IE, do not consume it
        if (!room(off, (uint16_t)(2 + ieLen), len)) return false;
        off = (uint16_t)(off + 2 + ieLen);
        if (id == 0x7E || id == 0x7F) return true; // HT1 / HT2
    }
    return room(off, 0, len);
}

// Uncompressed-next-header IPHC only. NHC (the compressed UDP Thread
// actually sends) returns false: the frame is still Thread, just not a
// Matter port we can see.
static bool udpDestInline(const uint8_t* p, uint16_t len, uint16_t& port) {
    if (len < 2 || (p[0] & 0xE0) != 0x60) return false;
    const uint8_t tf = (uint8_t)((p[0] >> 3) & 3);
    const uint8_t nh = (uint8_t)((p[0] >> 2) & 1);
    const uint8_t hlim = (uint8_t)(p[0] & 3);
    const uint8_t cid = (uint8_t)((p[1] >> 7) & 1);
    const uint8_t sac = (uint8_t)((p[1] >> 6) & 1);
    const uint8_t sam = (uint8_t)((p[1] >> 4) & 3);
    const uint8_t m = (uint8_t)((p[1] >> 3) & 1);
    const uint8_t dac = (uint8_t)((p[1] >> 2) & 1);
    const uint8_t dam = (uint8_t)(p[1] & 3);
    uint16_t o = 2;
    if (cid) o++;
    if (tf == 0) o = (uint16_t)(o + 4);
    else if (tf == 1) o = (uint16_t)(o + 3);
    else if (tf == 2) o = (uint16_t)(o + 1);
    if (o > len) return false;
    int next = -1;
    if (!nh) {
        if (o >= len) return false;
        next = p[o++];
    }
    if (hlim == 0) o++;
    if (!sac && sam == 0) o = (uint16_t)(o + 16);
    else if (!sac && sam == 1) o = (uint16_t)(o + 8);
    else if (!sac && sam == 2) o = (uint16_t)(o + 2);
    else if (sac && sam == 1) o = (uint16_t)(o + 8);
    else if (sac && sam == 2) o = (uint16_t)(o + 2);
    if (m) {
        if (!dac && dam == 0) o = (uint16_t)(o + 16);
        else if (!dac && dam == 1) o = (uint16_t)(o + 6);
        else if (!dac && dam == 2) o = (uint16_t)(o + 4);
        else if (!dac && dam == 3) o = (uint16_t)(o + 1);
        else if (dac && dam == 1) o = (uint16_t)(o + 6);
        else if (dac && dam == 2) o = (uint16_t)(o + 4);
        else if (dac && dam == 3) o = (uint16_t)(o + 1);
    } else {
        if (!dac && dam == 0) o = (uint16_t)(o + 16);
        else if (!dac && dam == 1) o = (uint16_t)(o + 8);
        else if (!dac && dam == 2) o = (uint16_t)(o + 2);
        else if (dac && dam == 1) o = (uint16_t)(o + 8);
        else if (dac && dam == 2) o = (uint16_t)(o + 2);
    }
    if (next != 17 || (uint32_t)o + 4u > len) return false;
    port = (uint16_t)((p[o + 2] << 8) | p[o + 3]);
    return true;
}

static bool is6lowpan(uint8_t b) {
    if (b == 0x41) return true;                 // uncompressed IPv6
    if ((b & 0xE0) == 0x60) return true;        // IPHC
    if ((b & 0xF8) == 0xC0) return true;        // FRAG1
    if ((b & 0xF8) == 0xE0) return true;        // FRAGN
    return false;
}

static bool parseBeacon(const uint8_t* p, uint16_t len, Parsed& o) {
    if (len < 2) return true;
    o.superframe = rd16(p);
    if (len < 4) return true;
    uint16_t off = 2;
    if (off >= len) return true;
    const uint8_t gts = p[off++];
    const uint8_t gtsN = (uint8_t)(gts & 7);
    if (gtsN) {
        if (off >= len) return false;
        off++; // GTS directions
        if (!room(off, (uint16_t)(gtsN * 3), len)) return false;
        off = (uint16_t)(off + gtsN * 3);
    }
    if (off >= len) return true;
    const uint8_t pend = p[off++];
    const uint8_t nShort = (uint8_t)(pend & 7);
    const uint8_t nExt = (uint8_t)((pend >> 4) & 7);
    const uint16_t skip = (uint16_t)(nShort * 2 + nExt * 8);
    if (!room(off, skip, len)) return false;
    off = (uint16_t)(off + skip);
    if ((uint16_t)(len - off) < 15 || p[off] != 0x00) return true;
    const uint8_t* z = p + off;
    o.zigbee = true;
    o.stackProfile = (uint8_t)(z[1] & 0x0F);
    o.nwkVersion = (uint8_t)(z[1] >> 4);
    o.routerCapacity = (z[2] & 0x04) != 0;
    o.deviceDepth = (uint8_t)((z[2] >> 3) & 0x0F);
    o.endDeviceCapacity = (z[2] & 0x80) != 0;
    memcpy(o.extPan, z + 3, 8);
    return true;
}

bool parse(const uint8_t* frame, uint16_t len, bool fcsPresent, Parsed& o) {
    memset(&o, 0, sizeof o);
    o.kind = Kind::Invalid;
    if (!frame) return false;
    if (fcsPresent) {
        if (!fcsOk(frame, len)) return false;
        len = (uint16_t)(len - 2);
    }
    if (len < 3) return false; // FCF + seq, the shortest ack
    const uint16_t fc = rd16(frame);
    o.frameType = (uint8_t)(fc & 7);
    o.security = (fc & 0x0008) != 0;
    o.ackReq = (fc & 0x0020) != 0;
    o.panCompress = (fc & 0x0040) != 0;
    o.version = (uint8_t)((fc >> 12) & 3);
    const uint8_t dstMode = (uint8_t)((fc >> 10) & 3);
    const uint8_t srcMode = (uint8_t)((fc >> 14) & 3);
    o.seqSuppressed = o.version >= 2 && (fc & 0x0100) != 0;
    const bool ie = o.version >= 2 && (fc & 0x0200) != 0;
    o.dest.mode = dstMode;
    o.src.mode = srcMode;

    uint16_t off = 2;
    if (!o.seqSuppressed) {
        if (!room(off, 1, len)) return false;
        o.seq = frame[off++];
    }
    bool dstPan = false, srcPan = false;
    if (!panPresence(o.version, dstMode, srcMode, o.panCompress, dstPan, srcPan)) return false;
    if (dstPan) {
        if (!room(off, 2, len)) return false;
        o.dest.pan = rd16(frame + off);
        o.dest.hasPan = true;
        off = (uint16_t)(off + 2);
    }
    if (!readAddr(frame, len, off, o.dest)) return false;
    if (srcPan) {
        if (!room(off, 2, len)) return false;
        o.src.pan = rd16(frame + off);
        o.src.hasPan = true;
        off = (uint16_t)(off + 2);
    }
    if (!readAddr(frame, len, off, o.src)) return false;
    if (o.security && !skipSecurity(frame, len, off, o)) return false;
    if (ie && !skipHeaderIes(frame, len, off)) return false;
    if (off > len) return false;
    o.payloadOff = off;
    o.payloadLen = (uint16_t)(len - off);

    if (o.security) { o.kind = Kind::Secured; return true; }
    if (o.frameType == 2) { o.kind = Kind::Ack; return true; }
    if (o.frameType == 3) { o.kind = Kind::Command; return true; }
    if (o.frameType == 0) {
        if (!parseBeacon(frame + off, o.payloadLen, o)) return false;
        o.kind = o.zigbee ? Kind::ZigbeeBeacon : Kind::Beacon;
        return true;
    }
    if (o.frameType == 1) {
        if (o.payloadLen && is6lowpan(frame[off])) {
            o.iphc = (frame[off] & 0xE0) == 0x60;
            uint16_t port = 0;
            if (o.iphc && udpDestInline(frame + off, o.payloadLen, port)) {
                o.hasUdpDest = true;
                o.udpDest = port;
                if (port == kMatterPort) { o.kind = Kind::Matter; return true; }
            }
            o.kind = Kind::Thread;
            return true;
        }
        o.kind = (o.version < 2) ? Kind::ZigbeeData : Kind::Data;
        return true;
    }
    o.kind = Kind::Data;
    return true;
}

static Network s_nets[kNets];
static uint8_t s_netN = 0;
static Hooks   s_hooks;

void setHooks(const Hooks& hooks) { s_hooks = hooks; }
void clearNetworks() { memset(s_nets, 0, sizeof s_nets); s_netN = 0; }
uint8_t networkCount() { return s_netN; }
const Network* networkAt(uint8_t index) { return index < s_netN ? &s_nets[index] : 0; }

static uint16_t panOf(const Parsed& p) {
    if (p.src.hasPan) return p.src.pan;
    if (p.dest.hasPan) return p.dest.pan;
    return 0xFFFF;
}

static Network* upsert(Kind kind, uint16_t pan, uint8_t channel, int8_t rssi, uint32_t nowMs) {
    for (uint8_t i = 0; i < s_netN; i++) {
        if (s_nets[i].kind == kind && s_nets[i].panId == pan) {
            s_nets[i].channel = channel;
            s_nets[i].rssi = rssi;
            s_nets[i].lastMs = nowMs;
            if (s_nets[i].hits < 0xFFFF) s_nets[i].hits++;
            return &s_nets[i];
        }
    }
    Network* n = 0;
    if (s_netN < kNets) n = &s_nets[s_netN++];
    else {
        uint8_t oldest = 0;
        for (uint8_t i = 1; i < kNets; i++)
            if (s_nets[i].lastMs < s_nets[oldest].lastMs) oldest = i;
        n = &s_nets[oldest];
        memset(n, 0, sizeof *n);
    }
    n->kind = kind;
    n->panId = pan;
    n->channel = channel;
    n->rssi = rssi;
    n->lastMs = nowMs;
    n->hits = 1;
    return n;
}

bool ingest(const uint8_t* frame, uint16_t len, int8_t rssi, uint8_t channel,
            uint32_t nowMs, bool fcsPresent, uint8_t lqi) {
    Parsed p;
    if (!parse(frame, len, fcsPresent, p)) return false;
    const uint8_t* psdu = frame;
    uint16_t plen = len;
    if (fcsPresent) plen = (uint16_t)(len - 2);
    (void)psdu;
    (void)plen;
    (void)lqi;

    Kind stored = p.kind;
    if (stored == Kind::ZigbeeBeacon || stored == Kind::ZigbeeData) stored = Kind::ZigbeeBeacon;
    // An ack has no PAN and is not a network. Everything else is remembered.
    if (stored == Kind::Ack) return true;

    Network* n = upsert(stored, panOf(p), channel, rssi, nowMs);
    if (p.zigbee) { memcpy(n->extPan, p.extPan, 8); n->hasExt = true; }
    if (s_hooks.onNetwork) s_hooks.onNetwork(*n, s_hooks.user);
    if (p.kind == Kind::Thread || p.kind == Kind::Matter) {
        if (s_hooks.onThread) s_hooks.onThread(p, rssi, channel, s_hooks.user);
#if ENABLE_IEEE802154
        sqw_ot_plat_receive(psdu, plen, rssi, lqi);
#endif
    }
    if (p.kind == Kind::Matter) {
        if (s_hooks.onMatter) s_hooks.onMatter(p, rssi, channel, s_hooks.user);
#if ENABLE_IEEE802154
        sqw_matter_receive(psdu, plen, rssi, channel);
#endif
    }
    return true;
}

static bool s_radio = false;
static uint8_t s_ch = 11;
#if SQW_IEEE802154_DRV
static uint32_t s_hopAt = 0;
#endif

#if SQW_IEEE802154_DRV
static const uint8_t kQ = 4;
struct RxSlot {
    uint8_t raw[128];
    uint8_t len;
    int8_t  rssi;
    uint8_t channel;
    uint8_t lqi;
    uint8_t used;
};
static RxSlot s_q[kQ];
static volatile uint8_t s_qHead = 0;

// Not IRAM_ATTR: the copy calls memcpy, and an IRAM function that calls
// flash is a link error. The driver invokes this from its RX path; a bench
// that finds it running with the cache off is the point to move the copy
// into a hand-rolled IRAM stub. C linkage so the pointer matches the
// driver's callback type.
extern "C" {
static void onRx(uint8_t* frame, esp_ieee802154_frame_info_t* info) {
    if (!frame) return;
    const uint8_t phr = (uint8_t)(frame[0] & 0x7F);
    // The driver replaces the FCS with RSSI and LQI, so the MAC is phr-2.
    uint8_t mac = (phr >= 2) ? (uint8_t)(phr - 2) : 0;
    if (mac > 125) mac = 125;
    uint8_t i = s_qHead;
    for (uint8_t n = 0; n < kQ; n++) {
        if (!s_q[i].used) {
            if (mac) memcpy(s_q[i].raw, frame + 1, mac);
            s_q[i].len = mac;
            s_q[i].rssi = info ? info->rssi : 0;
            s_q[i].channel = info && info->channel ? info->channel : s_ch;
            s_q[i].lqi = info ? info->lqi : 0;
            s_q[i].used = 1;
            break;
        }
        i = (uint8_t)((i + 1) % kQ);
    }
    esp_ieee802154_receive_handle_done(frame);
}

static esp_err_t onEnhAck(uint8_t*, esp_ieee802154_frame_info_t*, uint8_t*) {
    return ESP_FAIL; // listen only; never build an enhanced ack
}

extern "C" {
__attribute__((weak)) void esp_ieee802154_receive_done(uint8_t* frame, esp_ieee802154_frame_info_t* info) {
    onRx(frame, info);
}
__attribute__((weak)) void esp_ieee802154_receive_sfd_done(void) {}
__attribute__((weak)) void esp_ieee802154_transmit_done(const uint8_t*, const uint8_t*, esp_ieee802154_frame_info_t*) {}
__attribute__((weak)) void esp_ieee802154_transmit_failed(const uint8_t*, esp_ieee802154_tx_error_t) {}
__attribute__((weak)) void esp_ieee802154_transmit_sfd_done(uint8_t*) {}
__attribute__((weak)) void esp_ieee802154_energy_detect_done(int8_t) {}
__attribute__((weak)) void esp_ieee802154_receive_at_done(void) {}
}
}
#endif

bool driverPresent() {
#if SQW_IEEE802154_DRV
    return true;
#else
    return false;
#endif
}

bool radioOn() { return s_radio; }
uint8_t radioChannel() { return s_radio ? s_ch : 0; }

bool radioStart() {
#if SQW_IEEE802154_DRV
    if (s_radio) return true;
    esp_ieee802154_event_cb_list_t cbs;
    memset(&cbs, 0, sizeof cbs);
    cbs.rx_done_cb = onRx;
    cbs.enh_ack_generator_cb = onEnhAck;
    if (esp_ieee802154_event_callback_list_register(cbs) != ESP_OK) return false;
    if (esp_ieee802154_enable() != ESP_OK) return false;
    esp_ieee802154_set_promiscuous(true);
    esp_ieee802154_set_rx_when_idle(true);
    s_ch = 11;
    if (esp_ieee802154_set_channel(s_ch) != ESP_OK) { esp_ieee802154_disable(); return false; }
    if (esp_ieee802154_receive() != ESP_OK) { esp_ieee802154_disable(); return false; }
    s_radio = true;
    s_hopAt = millis();
    Serial.printf("[154] listening, channel %u, promiscuous\n", (unsigned)s_ch);
    return true;
#else
    return false;
#endif
}

void radioStop() {
#if SQW_IEEE802154_DRV
    if (!s_radio) return;
    esp_ieee802154_disable();
    s_radio = false;
    Serial.printf("[154] radio off\n");
#else
    s_radio = false;
#endif
}

bool begin() {
#if SQW_IEEE802154_DRV
    Serial.printf("[154] parser on, driver linked (radio idle until radioStart)\n");
#elif ENABLE_IEEE802154 && defined(ARDUINO)
    Serial.printf("[154] parser on, no esp_ieee802154 driver in this core\n");
#endif
    return true;
}

void poll(uint32_t nowMs) {
#if SQW_IEEE802154_DRV
    for (uint8_t i = 0; i < kQ; i++) {
        if (!s_q[i].used) continue;
        if (s_q[i].len)
            ingest(s_q[i].raw, s_q[i].len, s_q[i].rssi, s_q[i].channel, nowMs, false, s_q[i].lqi);
        s_q[i].used = 0;
    }
    if (s_radio && nowMs - s_hopAt >= 200) {
        s_hopAt = nowMs;
        s_ch = (s_ch >= 26) ? 11 : (uint8_t)(s_ch + 1);
        esp_ieee802154_set_channel(s_ch);
        esp_ieee802154_receive();
    }
#else
    (void)nowMs;
#endif
}

}  // namespace Ieee802154
