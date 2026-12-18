// SquachWatch-CYD — MM8108 channel plan, passive scan, beacon hook.
#include "halow_mm8108.h"
#if defined(HALOW_MM8108)
#include <stdio.h>
#include <string.h>
#if defined(ARDUINO)
#include <Arduino.h>
#endif

namespace Halow {

namespace {

struct Plan {
    Region   region;
    const char* name;
    uint32_t loKhz, hiKhz;
    uint8_t  n1; uint32_t c1;
    uint8_t  n2; uint32_t c2;
    uint8_t  n4; uint32_t c4;
    uint8_t  n8; uint32_t c8;
};

// Centers are the IEEE-style 1/2/4/8 MHz grid used for HaLow in each region.
// channel() also rejects a center whose occupied edges leave loKhz..hiKhz.
const Plan kPlans[] = {
    // US 902–928. 1 MHz: 902.5 .. 927.5. 2 MHz: 903 .. 927. 4 MHz: 905 .. 925. 8 MHz: 907, 915, 923.
    { Region::US, "US", 902000, 928000, 26, 902500, 13, 903000, 6, 905000, 3, 907000 },
    // EU 863–868. One 4 MHz channel fits; 8 MHz does not.
    { Region::EU, "EU", 863000, 868000,  5, 863500,  2, 864000, 1, 865500, 0, 0 },
    // UK extends the SRD plan to 870 MHz.
    { Region::UK, "UK", 863000, 870000,  7, 863500,  3, 864000, 1, 866000, 0, 0 },
    // AU 915–928.
    { Region::AU, "AU", 915000, 928000, 13, 915500,  6, 916000, 3, 917000, 1, 921000 },
    // JP 920.5–928 (ARIB STD-T108), 1 MHz centers 921.0 .. 927.0.
    { Region::JP, "JP", 920500, 928000,  7, 921000,  3, 922000, 1, 924000, 0, 0 },
};

const Plan* plan(Region r) {
    for (const Plan& p : kPlans) if (p.region == r) return &p;
    return nullptr;
}

bool pick(const Plan& p, uint16_t bw, uint8_t& n, uint32_t& center, uint32_t& step) {
    if (bw == 1000) { n = p.n1; center = p.c1; step = 1000; return n != 0; }
    if (bw == 2000) { n = p.n2; center = p.c2; step = 2000; return n != 0; }
    if (bw == 4000) { n = p.n4; center = p.c4; step = 4000; return n != 0; }
    if (bw == 8000) { n = p.n8; center = p.c8; step = 8000; return n != 0; }
    return false;
}

bool sameBssid(const uint8_t* a, const uint8_t* b) {
    return memcmp(a, b, 6) == 0;
}

}  // namespace

bool channel(Region region, uint16_t bwKhz, uint8_t number, Channel& out) {
    const Plan* p = plan(region);
    if (!p || number < 1) return false;
    uint8_t n = 0; uint32_t c0 = 0, step = 0;
    if (!pick(*p, bwKhz, n, c0, step) || number > n) return false;
    const uint32_t center = c0 + (uint32_t)(number - 1) * step;
    const uint32_t half = bwKhz / 2;
    if (center < p->loKhz + half || center + half > p->hiKhz) return false;
    out.region = region;
    out.bwKhz = bwKhz;
    out.number = number;
    out.centerKhz = center;
    return true;
}

uint8_t channelCount(Region region, uint16_t bwKhz) {
    const Plan* p = plan(region);
    if (!p) return 0;
    uint8_t n = 0; uint32_t c0 = 0, step = 0;
    if (!pick(*p, bwKhz, n, c0, step)) return 0;
    uint8_t kept = 0;
    Channel ch;
    for (uint8_t i = 1; i <= n; i++) if (channel(region, bwKhz, i, ch)) kept++;
    return kept;
}

const char* regionName(Region region) {
    const Plan* p = plan(region);
    return p ? p->name : "?";
}

bool parseBeacon(const FrameView& frame, Beacon& out) {
    out = Beacon();
    if (!frame.data || frame.len < 36) return false;
    if (frame.data[0] != 0x80) return false;          // mgmt, beacon, protocol 0
    if (frame.data[1] & 0x03) return false;           // to-DS / from-DS clear
    memcpy(out.bssid, frame.data + 16, 6);
    out.intervalTu = (uint16_t)frame.data[32] | ((uint16_t)frame.data[33] << 8);
    out.rssiDbm = frame.rssiDbm;
    out.channel = frame.channel;
    out.ssid[0] = 0;
    size_t i = 36;
    while (i + 2 <= frame.len) {
        const uint8_t id = frame.data[i];
        const uint8_t ln = frame.data[i + 1];
        if (i + 2u + ln > frame.len) return false;
        if (id == 0) {
            const uint8_t copy = ln > 32 ? 32 : ln;
            for (uint8_t k = 0; k < copy; k++) {
                const char c = (char)frame.data[i + 2 + k];
                out.ssid[k] = (c >= 32 && c < 127) ? c : '.';
            }
            out.ssid[copy] = 0;
        } else if (id == 3 && ln >= 1) {
            out.channel = frame.data[i + 2];
        }
        i += 2u + ln;
    }
    out.present = true;
    return true;
}

void scanStart(Scan& s, Region region, uint32_t dwellMs, uint32_t nowMs) {
    const BeaconHook hook = s.hook;
    void* ctx = s.hookCtx;
    s = Scan();
    s.hook = hook;
    s.hookCtx = ctx;
    s.region = region;
    s.dwellMs = dwellMs ? dwellMs : 100;
    s.changedAt = nowMs;
    s.total = channelCount(region, 1000);
    s.running = s.total > 0;
    s.index = 0;
}

const Channel* scanCurrent(const Scan& s, Channel& out) {
    if (!s.running || !s.total) return nullptr;
    if (!channel(s.region, 1000, (uint8_t)(s.index + 1), out)) return nullptr;
    return &out;
}

bool scanPoll(Scan& s, uint32_t nowMs) {
    if (!s.running || s.total < 2) return false;
    if ((uint32_t)(nowMs - s.changedAt) < s.dwellMs) return false;
    s.index = (uint8_t)((s.index + 1) % s.total);
    s.changedAt = nowMs;
    return true;
}

void scanSetHook(Scan& s, BeaconHook hook, void* ctx) {
    s.hook = hook;
    s.hookCtx = ctx;
}

bool scanNote(Scan& s, const FrameView& frame) {
    Beacon b;
    if (!parseBeacon(frame, b)) return false;
    int slot = -1;
    for (uint8_t i = 0; i < s.heardN; i++) {
        if (sameBssid(s.heard[i].bssid, b.bssid)) { slot = i; break; }
    }
    if (slot < 0) {
        if (s.heardN < BEACON_SLOTS) slot = s.heardN++;
        else slot = BEACON_SLOTS - 1; // newest replaces the last slot
    }
    s.heard[slot] = b;
    if (s.hook) s.hook(s.heard[slot], s.hookCtx);
    return true;
}

const char* firmwareNote() {
    return "Morse Micro MM8108 firmware and BCF are not shipped in SquachWatch. "
           "Load them from the MM-IoT-SDK (morselib) or morse-firmware; chip id 0x0809 is MM8108B2.";
}

BringUp bringUp() {
    BringUp r;
    r.busReady = false;
    r.firmwareBundled = false;
#if HALOW_REGION == 1
    r.region = Region::EU;
#elif HALOW_REGION == 2
    r.region = Region::UK;
#elif HALOW_REGION == 3
    r.region = Region::AU;
#elif HALOW_REGION == 4
    r.region = Region::JP;
#else
    r.region = Region::US;
#endif
    HalowBus::SpiPins pins;
    pins.sck = HALOW_SPI_SCK;
    pins.miso = HALOW_SPI_MISO;
    pins.mosi = HALOW_SPI_MOSI;
    pins.cs = HALOW_SPI_CS;
    pins.irq = HALOW_SPI_IRQ;
    pins.reset = HALOW_SPI_RST;
    pins.busy = HALOW_SPI_BUSY;
    pins.hz = HALOW_SPI_HZ;
#if HALOW_BUS_SDIO
    snprintf(r.detail, sizeof r.detail, "SDIO named, host not started");
#else
    HalowBus::BusOps ops;
    if (HalowBus::bindSpi(pins, ops)) {
        r.busReady = true;
        snprintf(r.detail, sizeof r.detail, "SPI ready, register map is the SDK's");
    } else {
        snprintf(r.detail, sizeof r.detail, "bus idle");
    }
#endif
#if defined(ARDUINO)
    Serial.printf("[halow] MM8108 region %s; %s\n", regionName(r.region), r.detail);
    Serial.printf("[halow] %s\n", firmwareNote());
#endif
    return r;
}

}  // namespace Halow
#endif
