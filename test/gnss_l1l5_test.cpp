// SquachWatch-CYD — L1+L5 NMEA signal ids, UBX-NAV-PVT/SIG, receiver profiles.
#include "gnss.h"
#include "test_util.h"
#include <cstdio>
#include <cstring>

static const char* nmea(const char* body) {
    static char buf[160];
    uint8_t sum = 0;
    for (const char* p = body; *p; p++) sum ^= (uint8_t)*p;
    snprintf(buf, sizeof buf, "$%s*%02X\r\n", body, sum);
    return buf;
}

static void put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t* p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

static size_t ubx(uint8_t* out, uint8_t cls, uint8_t id, const uint8_t* pay, uint16_t len) {
    out[0] = 0xB5; out[1] = 0x62; out[2] = cls; out[3] = id;
    put16(out + 4, len);
    if (len) memcpy(out + 6, pay, len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6u + len; i++) { a = (uint8_t)(a + out[i]); b = (uint8_t)(b + a); }
    out[6 + len] = a; out[7 + len] = b;
    return 8u + len;
}

struct Frame {
    uint8_t cls, id;
    const uint8_t* pay;
    uint16_t len;
    size_t next;
};

static bool nextFrame(const uint8_t* b, size_t n, size_t at, Frame& f) {
    if (at + 8 > n || b[at] != 0xB5 || b[at + 1] != 0x62) return false;
    const uint16_t len = (uint16_t)b[at + 4] | ((uint16_t)b[at + 5] << 8);
    if (at + 8u + len > n) return false;
    uint8_t a = 0, c = 0;
    for (size_t i = at + 2; i < at + 6u + len; i++) { a = (uint8_t)(a + b[i]); c = (uint8_t)(c + a); }
    if (b[at + 6 + len] != a || b[at + 7 + len] != c) return false;
    f.cls = b[at + 2]; f.id = b[at + 3]; f.pay = b + at + 6; f.len = len; f.next = at + 8u + len;
    return true;
}

static bool hasKey(const Frame& f, uint32_t key, uint8_t val) {
    if (f.cls != 0x06 || f.id != 0x8A || f.len < 4 || f.pay[1] != 0x01) return false;
    for (uint16_t i = 4; i + 5 <= f.len; i = (uint16_t)(i + 5)) {
        const uint32_t k = (uint32_t)f.pay[i] | ((uint32_t)f.pay[i + 1] << 8) |
                           ((uint32_t)f.pay[i + 2] << 16) | ((uint32_t)f.pay[i + 3] << 24);
        if (k == key && f.pay[i + 4] == val) return true;
    }
    return false;
}

static int countFrames(const uint8_t* b, size_t n) {
    int c = 0;
    size_t at = 0;
    Frame f;
    while (nextFrame(b, n, at, f)) { c++; at = f.next; }
    return c;
}

int main() {
    suite("Signal id hex, and a GSV without one still behaves");
    ck("7", GnssL1L5::hexSignal("7") == 7);
    ck("B is 11", GnssL1L5::hexSignal("B") == 11);
    ck("lowercase", GnssL1L5::hexSignal("a") == 10);
    ck("junk", GnssL1L5::hexSignal("G") == -1);
    Gnss::reset();
    Gnss::sentence(nmea("GPGSV,1,1,01,01,40,083,40"), 1000);
    ck("no signal id: one in view, one heard", Gnss::sky().view == 1 && Gnss::sky().heard == 1);
    Gnss::sentence(nmea("GPGSV,1,1,02,01,40,083,40,02,10,100,30"), 1000);
    ck("a new cycle replaces, as before", Gnss::sky().view == 2 && Gnss::sky().heard == 2);
    char st[32];
    ck("no band tag yet", Gnss::status(1000, st, sizeof st) && strstr(st, "FINDING") && !strstr(st, "L1"));

    suite("L1 and L5 across GPS, Galileo and BeiDou");
    Gnss::reset();
    Gnss::sentence(nmea("GNRMC,123519.00,A,4807.03800,N,01131.00000,E,0.0,0.0,280926,,,A"), 1000);
    Gnss::sentence(nmea("GNGGA,123520.00,4807.03800,N,01131.00000,E,1,08,0.9,545.4,M,46.9,M,,"), 2000);
    ck("GGA fix is unchanged", Gnss::fix().valid && Gnss::fix().lat7 == 481173000 && Gnss::fix().used == 8);
    Gnss::status(2000, st, sizeof st);
    ck("status has no band until a signal id", strcmp(st, "FIX 8 SATS") == 0);
    // GPS L1C/A id 1: 4 in view, 1 heard. GPS L5-I id 7: 3 in view, 2 heard.
    Gnss::sentence(nmea("GPGSV,1,1,04,01,40,083,46,02,17,308,,03,07,344,,04,22,228,,1"), 2100);
    Gnss::sentence(nmea("GPGSV,1,1,03,01,40,083,40,02,17,308,35,03,10,100,,7"), 2100);
    // Galileo E1 id 7, E5a id 1.
    Gnss::sentence(nmea("GAGSV,1,1,01,11,30,090,28,7"), 2100);
    Gnss::sentence(nmea("GAGSV,1,1,01,11,30,090,22,1"), 2100);
    // BeiDou B1I id 1, B2a id 5. B2I id B is L5 but not B2a.
    Gnss::sentence(nmea("GBGSV,1,1,01,20,20,100,30,1"), 2100);
    Gnss::sentence(nmea("GBGSV,1,1,01,20,20,100,18,5"), 2100);
    Gnss::sentence(nmea("GBGSV,1,1,01,21,20,100,12,B"), 2100);
    const GnssL1L5::Signals& g = GnssL1L5::signals();
    ck("GPS L1 and L5", g.gpsL1 == 1 && g.gpsL5 == 2);
    ck("Galileo E1 and E5a", g.galE1 == 1 && g.galE5a == 1);
    ck("BeiDou B1 and B2a", g.bdsB1 == 1 && g.bdsB2a == 1);
    ck("both bands", (g.bands & GnssL1L5::BAND_L1) && (g.bands & GnssL1L5::BAND_L5));
    ck("three constellations", (g.constellations & GnssL1L5::CON_GPS) &&
       (g.constellations & GnssL1L5::CON_GAL) && (g.constellations & GnssL1L5::CON_BDS));
    // Headline sky is the busiest signal per talker, then summed across talkers:
    // GPS max(4,3)=4 in view and max(1,2)=2 heard; Galileo 1/1; BeiDou max of the
    // three cycles is 1/1.
    ck("sky does not double-count a satellite on two bands", Gnss::sky().view == 6 && Gnss::sky().heard == 4);
    Gnss::status(2100, st, sizeof st);
    ck("status names both bands", strcmp(st, "FIX 8 SATS L1+L5") == 0);
    char line[48];
    GnssL1L5::format(line, sizeof line);
    ck("format line", strcmp(line, "L1+L5 q1 GPS+GAL+BDS") == 0);
    ck("GGA quality", g.nmeaQuality == 1);

    suite("UBX-NAV-PVT and NAV-SIG");
    uint8_t pay[92];
    memset(pay, 0, sizeof pay);
    put16(pay + 4, 2026); pay[6] = 9; pay[7] = 28; pay[8] = 12; pay[9] = 35; pay[10] = 20;
    pay[11] = 0x03;          // valid date and time
    pay[20] = 3;             // 3D
    pay[21] = 0x01 | (2 << 6); // gnssFixOk, carrier fixed
    pay[23] = 10;
    put32(pay + 24, (uint32_t)115166666); // lon
    put32(pay + 28, (uint32_t)481173000); // lat
    put32(pay + 36, 545400);              // hMSL mm
    put32(pay + 40, 1800);                // hAcc mm
    uint8_t frame[128];
    size_t fn = ubx(frame, 0x01, 0x07, pay, 92);
    frame[fn - 1] ^= 0xFF;
    Gnss::reset();
    for (size_t i = 0; i < fn; i++) Gnss::feed((char)frame[i], 3000);
    ck("bad checksum is not a fix", !Gnss::fix().valid && GnssL1L5::ubxBad() == 1 && GnssL1L5::ubxOk() == 0);
    frame[fn - 1] ^= 0xFF;
    for (size_t i = 0; i < fn; i++) Gnss::feed((char)frame[i], 4000);
    ck("PVT is a 3D fix", Gnss::fix().valid && Gnss::fix().lat7 == 481173000 && Gnss::fix().lon7 == 115166666);
    ck("altitude from hMSL", Gnss::fix().altM == 545);
    ck("accuracy from hAcc", Gnss::fix().accM == 2 && Gnss::fix().used == 10);
    ck("epoch from the PVT", Gnss::fix().epoch == Gnss::toEpoch(2026, 9, 28, 12, 35, 20));
    ck("ubx counted", GnssL1L5::ubxOk() == 1);
    // NAV-SIG: GPS L1C/A, GPS L5 I, Galileo E1 C, Galileo E5a I, BeiDou B1I, BeiDou B2a.
    // iono model 8 on the L5 block: dual-frequency.
    const uint8_t sigs[][2] = { {0, 0}, {0, 6}, {2, 0}, {2, 3}, {3, 0}, {3, 7} };
    uint8_t sigPay[8 + 6 * 16];
    memset(sigPay, 0, sizeof sigPay);
    sigPay[5] = 6;
    for (int i = 0; i < 6; i++) {
        uint8_t* b = sigPay + 8 + i * 16;
        b[0] = sigs[i][0]; b[2] = sigs[i][1];
        b[6] = 30; b[7] = 5; // cno, code+carrier locked
        if (i == 1) b[9] = 8;
    }
    fn = ubx(frame, 0x01, 0x43, sigPay, (uint16_t)sizeof sigPay);
    for (size_t i = 0; i < fn; i++) Gnss::feed((char)frame[i], 5000);
    const GnssL1L5::Signals& u = GnssL1L5::signals();
    ck("SIG bands", u.gpsL1 == 1 && u.gpsL5 == 1 && u.galE1 == 1 && u.galE5a == 1 && u.bdsB1 == 1 && u.bdsB2a == 1);
    ck("dual-frequency iono and carrier", u.dualFreqIono && u.carrSoln == 2 && u.gnssFixOk && u.ubxFix == 3);
    GnssL1L5::format(line, sizeof line);
    ck("format from PVT", strcmp(line, "L1+L5 3D GPS+GAL+BDS") == 0);
    char cols[80];
    ck("log columns", GnssL1L5::logColumns(cols, sizeof cols) > 0 &&
       strcmp(cols, ",3D,L1+L5,GPS+GAL+BDS,0,1800,1") == 0);

    suite("A 0xB5 that is not UBX does not eat the next sentence");
    Gnss::reset();
    Gnss::feed((char)0xB5, 0);
    const char* gga = nmea("GNGGA,000000.00,4807.03800,N,01131.00000,E,1,05,1.0,10.0,M,0.0,M,,");
    for (const char* p = gga; *p; p++) Gnss::feed(*p, 6000);
    ck("sentence after a stray 0xB5", Gnss::fix().valid && Gnss::fix().used == 5);

    suite("Receiver profiles");
    uint8_t cfg[512];
    const size_t m10 = GnssL1L5::config(GnssL1L5::Profile::UbloxM10L5, GnssL1L5::Bus::Uart, cfg, sizeof cfg);
    ck("M10-L5 UART is two frames", m10 > 0 && countFrames(cfg, m10) == 2);
    Frame f;
    ck("first frame parses", nextFrame(cfg, m10, 0, f));
    ck("RAM layer, L1C/A, NMEA 4.11, UART1 PVT",
       hasKey(f, 0x10310001, 1) && hasKey(f, 0x20930001, 42) && hasKey(f, 0x20910007, 1));
    ck("L5 and L2 are not in the first frame", !hasKey(f, 0x10310004, 1) && !hasKey(f, 0x10310003, 1));
    ck("not the I2C rate key", !hasKey(f, 0x20910006, 1));
    ck("second frame parses", nextFrame(cfg, m10, f.next, f));
    ck("L5, E5a, B2a", hasKey(f, 0x10310004, 1) && hasKey(f, 0x10310009, 1) && hasKey(f, 0x10310028, 1));
    const size_t i2c = GnssL1L5::config(GnssL1L5::Profile::UbloxM10L5, GnssL1L5::Bus::I2c, cfg, sizeof cfg);
    nextFrame(cfg, i2c, 0, f);
    ck("I2C uses the DDC rate key", hasKey(f, 0x20910006, 1) && !hasKey(f, 0x20910007, 1));
    const size_t f9 = GnssL1L5::config(GnssL1L5::Profile::UbloxF9, GnssL1L5::Bus::Uart, cfg, sizeof cfg);
    ck("F9 is three frames", countFrames(cfg, f9) == 3);
    nextFrame(cfg, f9, 0, f);
    const size_t afterCore = f.next;
    nextFrame(cfg, f9, afterCore, f);
    ck("F9's second frame is L2/E5b", hasKey(f, 0x10310003, 1) && hasKey(f, 0x1031000a, 1));
    nextFrame(cfg, f9, f.next, f);
    ck("F9's L5 frame is separate", hasKey(f, 0x10310004, 1));
    const size_t x20 = GnssL1L5::config(GnssL1L5::Profile::UbloxZedx20p, GnssL1L5::Bus::Spi, cfg, sizeof cfg);
    ck("X20 is three frames", countFrames(cfg, x20) == 3);
    nextFrame(cfg, x20, 0, f);
    ck("SPI rate key", hasKey(f, 0x2091000a, 1));
    ck("names", !strcmp(GnssL1L5::profileName(GnssL1L5::Profile::UbloxM10L5), "u-blox M10-L5") &&
               !strcmp(GnssL1L5::profileName(GnssL1L5::Profile::QuectelLc29h), "Quectel LC29H"));
    ck("a short buffer is refused", GnssL1L5::config(GnssL1L5::Profile::UbloxM10L5, GnssL1L5::Bus::Uart, cfg, 8) == 0);

    const size_t q = GnssL1L5::config(GnssL1L5::Profile::QuectelLc29h, GnssL1L5::Bus::Uart, cfg, sizeof cfg);
    const size_t qi = GnssL1L5::config(GnssL1L5::Profile::QuectelLc29h, GnssL1L5::Bus::I2c, cfg, sizeof cfg);
    ck("LC29H UART and I2C are the same sentences", q > 0 && q == qi);
    cfg[q] = 0;
    ck("PAIR066 enables GPS Galileo BeiDou QZSS", strstr((char*)cfg, "$PAIR066,1,0,1,1,1,0*") != nullptr);
    ck("GGA GSV RMC and PQTM", strstr((char*)cfg, "$PAIR062,0,1*") && strstr((char*)cfg, "$PAIR062,3,1*") &&
       strstr((char*)cfg, "$PAIR062,4,1*") && strstr((char*)cfg, "$PQTMCFGCNST,W,1,0,1,1,1,0*") != nullptr);
    bool sumsOk = true;
    for (size_t i = 0; i < q; ) {
        if (cfg[i] != '$') { sumsOk = false; break; }
        size_t star = i + 1;
        uint8_t sum = 0;
        while (star < q && cfg[star] != '*') { sum ^= cfg[star]; star++; }
        if (star + 5 > q || cfg[star + 3] != '\r' || cfg[star + 4] != '\n') { sumsOk = false; break; }
        char hex[3] = { (char)cfg[star + 1], (char)cfg[star + 2], 0 };
        unsigned got = 0;
        sscanf(hex, "%02X", &got);
        if ((unsigned)sum != got) sumsOk = false;
        i = star + 5;
    }
    ck("every LC29H checksum", sumsOk);

    Gnss::reset();
    ck("reset clears the band", GnssL1L5::signals().bands == 0 && GnssL1L5::logColumns(cols, sizeof cols) > 0 &&
       strcmp(cols, ",nofix,none,none,0,0,0") == 0);

    return report();
}
