// SquachWatch-CYD — MM8108 channel plan, beacon hook, SPI/SDIO transport.
#include "halow_mm8108.h"
#include "test_util.h"
#include <cstdio>
#include <cstring>

static int g_hooks = 0;
static void onBeacon(const Halow::Beacon&, void*) { g_hooks++; }

static size_t beacon(uint8_t* o, const uint8_t bssid[6], const char* ssid, uint8_t ch) {
    memset(o, 0, 80);
    o[0] = 0x80;
    memset(o + 4, 0xFF, 6);
    memcpy(o + 10, bssid, 6);
    memcpy(o + 16, bssid, 6);
    o[32] = 100; // beacon interval TU, little-endian
    size_t i = 36;
    const size_t sl = strlen(ssid);
    o[i++] = 0; o[i++] = (uint8_t)sl;
    memcpy(o + i, ssid, sl); i += sl;
    o[i++] = 3; o[i++] = 1; o[i++] = ch;
    return i;
}

struct Mem {
    uint8_t m[64];
    bool claimed = false;
};
static bool memClaim(void* c) { static_cast<Mem*>(c)->claimed = true; return true; }
static void memRelease(void* c) { static_cast<Mem*>(c)->claimed = false; }
static bool memRead8(void* c, uint32_t addr, uint8_t* out) {
    Mem* m = static_cast<Mem*>(c);
    if (!m->claimed || addr >= sizeof m->m) return false;
    *out = m->m[addr];
    return true;
}

struct Ram { uint8_t m[32]; };
static bool cmd52(void* c, bool write, uint32_t addr, uint8_t* byte) {
    Ram* r = static_cast<Ram*>(c);
    if (addr >= sizeof r->m || !byte) return false;
    if (write) r->m[addr] = *byte;
    else *byte = r->m[addr];
    return true;
}
static bool cmd53(void* c, bool write, uint32_t addr, uint8_t* data, size_t n, bool increment) {
    Ram* r = static_cast<Ram*>(c);
    if (!increment || addr + n > sizeof r->m || !data) return false;
    if (write) memcpy(r->m + addr, data, n);
    else memcpy(data, r->m + addr, n);
    return true;
}

static bool edgesInside(Halow::Region region, uint32_t lo, uint32_t hi) {
    const uint16_t bws[] = { 1000, 2000, 4000, 8000 };
    for (uint16_t bw : bws) {
        for (uint8_t n = 1; n <= 40; n++) {
            Halow::Channel ch;
            if (!Halow::channel(region, bw, n, ch)) continue;
            const uint32_t half = bw / 2;
            if (ch.centerKhz < lo + half || ch.centerKhz + half > hi) return false;
            if (ch.number != n || ch.bwKhz != bw || ch.region != region) return false;
        }
    }
    return true;
}

int main() {
    suite("Regional 1 MHz plan");
    Halow::Channel ch;
    ck("US has 26 one-MHz channels", Halow::channelCount(Halow::Region::US, 1000) == 26);
    ck("US ch1 is 902.5 MHz", Halow::channel(Halow::Region::US, 1000, 1, ch) && ch.centerKhz == 902500);
    ck("US ch26 is 927.5 MHz", Halow::channel(Halow::Region::US, 1000, 26, ch) && ch.centerKhz == 927500);
    ck("US ch27 is not a channel", !Halow::channel(Halow::Region::US, 1000, 27, ch));
    ck("US ch0 is not a channel", !Halow::channel(Halow::Region::US, 1000, 0, ch));
    ck("EU 5, UK 7, UK is the wider plan",
       Halow::channelCount(Halow::Region::EU, 1000) == 5 &&
       Halow::channelCount(Halow::Region::UK, 1000) == 7);
    ck("UK ch7 is 869.5 MHz", Halow::channel(Halow::Region::UK, 1000, 7, ch) && ch.centerKhz == 869500);
    ck("AU 13 from 915.5", Halow::channelCount(Halow::Region::AU, 1000) == 13 &&
       Halow::channel(Halow::Region::AU, 1000, 1, ch) && ch.centerKhz == 915500);
    ck("JP 7 from 921.0", Halow::channelCount(Halow::Region::JP, 1000) == 7 &&
       Halow::channel(Halow::Region::JP, 1000, 1, ch) && ch.centerKhz == 921000 &&
       Halow::channel(Halow::Region::JP, 1000, 7, ch) && ch.centerKhz == 927000);
    ck("US 2 MHz ch1 is 903 MHz", Halow::channel(Halow::Region::US, 2000, 1, ch) && ch.centerKhz == 903000);
    ck("EU has no 8 MHz channel", Halow::channelCount(Halow::Region::EU, 8000) == 0);
    ck("US edges stay in 902-928", edgesInside(Halow::Region::US, 902000, 928000));
    ck("EU edges stay in 863-868", edgesInside(Halow::Region::EU, 863000, 868000));
    ck("UK edges stay in 863-870", edgesInside(Halow::Region::UK, 863000, 870000));
    ck("AU edges stay in 915-928", edgesInside(Halow::Region::AU, 915000, 928000));
    ck("JP edges stay in 920.5-928", edgesInside(Halow::Region::JP, 920500, 928000));
    ck("names", !strcmp(Halow::regionName(Halow::Region::US), "US") &&
               !strcmp(Halow::regionName(Halow::Region::JP), "JP"));

    suite("Passive scan");
    Halow::Scan scan;
    Halow::scanStart(scan, Halow::Region::US, 100, 1000);
    ck("starts on channel 1", Halow::scanCurrent(scan, ch) && ch.number == 1 && ch.bwKhz == 1000);
    ck("dwell holds", !Halow::scanPoll(scan, 1099));
    ck("dwell advances", Halow::scanPoll(scan, 1100) && Halow::scanCurrent(scan, ch) && ch.number == 2);
    bool saw26 = false, back = false;
    for (int i = 0; i < 30; i++) {
        Halow::scanPoll(scan, 1100 + (uint32_t)(i + 1) * 100);
        if (Halow::scanCurrent(scan, ch) && ch.number == 26) saw26 = true;
        if (saw26 && ch.number == 1) { back = true; break; }
    }
    ck("scan visits ch26 and wraps", saw26 && back);

    suite("Beacon capture");
    const uint8_t bssid[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
    uint8_t raw[80];
    const size_t n = beacon(raw, bssid, "halow-net", 6);
    Halow::FrameView fv{ raw, n, -47, 1, 0 };
    Halow::Beacon b;
    ck("parses", Halow::parseBeacon(fv, b));
    ck("bssid ssid channel rssi", memcmp(b.bssid, bssid, 6) == 0 && !strcmp(b.ssid, "halow-net") &&
       b.channel == 6 && b.rssiDbm == -47 && b.intervalTu == 100);
    raw[0] = 0x40; // probe request
    ck("a probe request is not a beacon", !Halow::parseBeacon(fv, b));
    raw[0] = 0x80;
    fv.len = 40; // IE length runs off the end
    raw[37] = 20;
    ck("a truncated IE is refused", !Halow::parseBeacon(fv, b));
    fv.len = n;
    raw[37] = (uint8_t)strlen("halow-net");
    g_hooks = 0;
    Halow::scanSetHook(scan, onBeacon, nullptr);
    ck("scan stores it", Halow::scanNote(scan, fv));
    fv.rssiDbm = -30;
    ck("same BSSID refreshes", Halow::scanNote(scan, fv) && scan.heardN == 1 && scan.heard[0].rssiDbm == -30);
    ck("hook ran twice", g_hooks == 2);

    suite("SPI and SDIO transport");
    Mem mem;
    memset(mem.m, 0, sizeof mem.m);
    mem.m[0x10] = 0x09; mem.m[0x11] = 0x08;
    HalowBus::BusOps bus{};
    bus.claim = memClaim; bus.release = memRelease; bus.read8 = memRead8; bus.ctx = &mem;
    const HalowBus::Identify id = HalowBus::readChipId(bus, 0x10);
    ck("0x0809 is MM8108B2", id.ok && id.chipId == HalowBus::MM8108B2_CHIP_ID && id.isMm8108);
    mem.m[0x10] = 0x01;
    const HalowBus::Identify other = HalowBus::readChipId(bus, 0x10);
    ck("a different id is not an MM8108", other.ok && !other.isMm8108);
    Ram ram;
    memset(ram.m, 0, sizeof ram.m);
    HalowBus::SdioOps sdio{ cmd52, cmd53, &ram };
    HalowBus::BusOps sd{};
    ck("adopt SDIO", HalowBus::adoptSdio(sdio, sd));
    HalowBus::setSdioAddr(4);
    const uint8_t tx[] = { 1, 2, 3, 4 };
    uint8_t rx[4] = {};
    ck("CMD53 write", HalowBus::exchange(sd, tx, nullptr, 4));
    ck("CMD53 read", HalowBus::exchange(sd, nullptr, rx, 4) && memcmp(rx, tx, 4) == 0);
    HalowBus::SpiPins pins;
    pins.sck = 1; pins.miso = 2; pins.mosi = 3; pins.cs = 4;
    HalowBus::BusOps spi{};
    ck("host build does not claim SPI", !HalowBus::bindSpi(pins, spi));
    ck("SDIO controller is not started here", !HalowBus::bindSdio(HalowBus::SdioPins{}, spi));
    const Halow::BringUp up = Halow::bringUp();
    ck("firmware is not bundled", !up.firmwareBundled && strstr(Halow::firmwareNote(), "not shipped") &&
       strstr(Halow::firmwareNote(), "BCF") && strstr(Halow::firmwareNote(), "0x0809"));
    ck("bring-up leaves the bus idle", !up.busReady && strstr(up.detail, "bus idle"));

    return report();
}
