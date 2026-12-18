// SquachWatch-CYD — L1+L5 GNSS parser and receiver profiles. See gnss_l1l5.h.
#include "gnss_l1l5.h"
#if defined(GNSS_DUAL_BAND_L1_L5)
#include "gnss.h"
#include <string.h>
#include <stdio.h>

namespace GnssL1L5 {

namespace {

enum Named : uint8_t {
    N_NONE = 0, N_GPSL1, N_GPSL5, N_GALE1, N_GALE5A, N_BDSB1, N_BDSB2A, N_COUNT
};

struct Slot {
    char    talker[2];
    int8_t  sig = 0;
    uint8_t view = 0, heard = 0, heardNow = 0;
    uint8_t band = 0, con = 0, named = N_NONE;
    bool    used = false;
};

constexpr int SLOT_N = 12;
Slot     s_slot[SLOT_N];
uint8_t  s_ubxGpsL1 = 0, s_ubxGpsL5 = 0, s_ubxGalE1 = 0, s_ubxGalE5a = 0;
uint8_t  s_ubxBdsB1 = 0, s_ubxBdsB2a = 0;
uint8_t  s_ubxBands = 0, s_ubxCons = 0;
uint8_t  s_nmeaQ = 0, s_nmeaUsed = 0;
uint8_t  s_ubxFix = 0, s_carr = 0, s_ubxUsed = 0;
bool     s_fixOk = false, s_diff = false, s_dual = false, s_haveUbx = false;
uint32_t s_hAcc = 0;
uint32_t s_ubxGood = 0, s_ubxBad = 0;

enum St : uint8_t { ST_IDLE, ST_B5, ST_CLS, ST_ID, ST_LEN0, ST_LEN1, ST_PAY, ST_CKA, ST_CKB, ST_DROP };
St       s_st = ST_IDLE;
uint8_t  s_cls = 0, s_id = 0, s_ckA = 0, s_ckB = 0, s_gotA = 0;
uint16_t s_len = 0, s_got = 0, s_drop = 0;
uint8_t  s_pay[512];

Signals  s_pub;

void classifyNmea(const char* t, int sig, uint8_t& band, uint8_t& con, uint8_t& named) {
    band = 0; con = 0; named = N_NONE;
    const bool gp = t[0] == 'G' && t[1] == 'P';
    const bool gq = t[0] == 'G' && t[1] == 'Q';
    const bool ga = t[0] == 'G' && t[1] == 'A';
    const bool gb = (t[0] == 'G' && t[1] == 'B') || (t[0] == 'B' && t[1] == 'D');
    const bool gl = t[0] == 'G' && t[1] == 'L';
    if (gp || gq) {
        con = gp ? CON_GPS : CON_QZSS;
        if (sig == 1) { band = BAND_L1; if (gp) named = N_GPSL1; }
        else if (sig == 7 || sig == 8) { band = BAND_L5; if (gp) named = N_GPSL5; }
    } else if (ga) {
        con = CON_GAL;
        if (sig == 7) { band = BAND_L1; named = N_GALE1; }       // E1 (L1-BC)
        else if (sig == 1) { band = BAND_L5; named = N_GALE5A; } // E5a
    } else if (gb) {
        con = CON_BDS;
        if (sig >= 1 && sig <= 4) { band = BAND_L1; named = N_BDSB1; } // B1I/B1Q/B1C/B1A
        else if (sig == 5) { band = BAND_L5; named = N_BDSB2A; }       // B2a
        else if (sig == 6 || sig == 7 || sig == 0xB) band = BAND_L5;   // B2b, B2 a+b, B2I
    } else if (gl) {
        con = CON_GLO;
        if (sig == 1 || sig == 2) band = BAND_L1;
    }
}

Slot* findSlot(const char* t, int sig, bool create) {
    for (int i = 0; i < SLOT_N; i++) {
        Slot& s = s_slot[i];
        if (s.used && s.talker[0] == t[0] && s.talker[1] == t[1] && s.sig == (int8_t)sig) return &s;
    }
    if (!create) return nullptr;
    for (int i = 0; i < SLOT_N; i++) {
        if (s_slot[i].used) continue;
        Slot& s = s_slot[i];
        s.used = true;
        s.talker[0] = t[0]; s.talker[1] = t[1];
        s.sig = (int8_t)sig;
        s.view = s.heard = s.heardNow = 0;
        return &s;
    }
    return nullptr;
}

void addSat(uint8_t& n) { if (n < 255) n++; }

void onSig(const uint8_t* p, uint16_t len) {
    if (len < 8) return;
    const uint8_t n = p[5];
    if ((uint16_t)(8 + (uint16_t)n * 16) > len) return;
    s_ubxGpsL1 = s_ubxGpsL5 = s_ubxGalE1 = s_ubxGalE5a = 0;
    s_ubxBdsB1 = s_ubxBdsB2a = 0;
    s_ubxBands = s_ubxCons = 0;
    s_dual = false;
    for (uint8_t i = 0; i < n; i++) {
        const uint8_t* b = p + 8 + (uint16_t)i * 16;
        const uint8_t gnss = b[0], sig = b[2], cno = b[6], q = b[7], iono = b[9];
        if (iono == 8) s_dual = true;
        if (!(cno > 0 && q >= 4)) continue;
        if (gnss == 0) { // GPS
            s_ubxCons |= CON_GPS;
            if (sig == 0) { addSat(s_ubxGpsL1); s_ubxBands |= BAND_L1; }
            else if (sig == 6 || sig == 7) { addSat(s_ubxGpsL5); s_ubxBands |= BAND_L5; }
        } else if (gnss == 2) { // Galileo
            s_ubxCons |= CON_GAL;
            if (sig == 0 || sig == 1) { addSat(s_ubxGalE1); s_ubxBands |= BAND_L1; }
            else if (sig == 3 || sig == 4) { addSat(s_ubxGalE5a); s_ubxBands |= BAND_L5; }
        } else if (gnss == 3) { // BeiDou
            s_ubxCons |= CON_BDS;
            if (sig <= 1 || sig == 5 || sig == 6) { addSat(s_ubxBdsB1); s_ubxBands |= BAND_L1; }
            else if (sig == 7 || sig == 8) { addSat(s_ubxBdsB2a); s_ubxBands |= BAND_L5; }
        } else if (gnss == 5) { // QZSS
            s_ubxCons |= CON_QZSS;
            if (sig == 0) s_ubxBands |= BAND_L1;
            else if (sig == 8 || sig == 9) s_ubxBands |= BAND_L5;
        } else if (gnss == 6) { // GLONASS, L1 only
            s_ubxCons |= CON_GLO;
            if (sig == 0) s_ubxBands |= BAND_L1;
        }
    }
}

uint16_t rd16(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
uint32_t rd32(const uint8_t* p) { return (uint32_t)rd16(p) | ((uint32_t)rd16(p + 2) << 16); }
int32_t  rdS32(const uint8_t* p) { return (int32_t)rd32(p); }

void onPvt(const uint8_t* p, uint16_t len, uint32_t nowMs) {
    if (len < 92) return;
    const uint8_t fixType = p[20];
    const uint8_t flags = p[21];
    const uint16_t flags3 = rd16(p + 78);
    s_haveUbx = true;
    s_ubxFix = fixType;
    s_fixOk = (flags & 0x01) != 0;
    s_diff = (flags & 0x02) != 0;
    s_carr = (uint8_t)((flags >> 6) & 0x03);
    s_ubxUsed = p[23];
    s_hAcc = rd32(p + 40);
    const bool invalid = (flags3 & 0x01) != 0;
    if (s_fixOk && !invalid && fixType >= 2 && fixType <= 4) {
        const int32_t lon = rdS32(p + 24);
        const int32_t lat = rdS32(p + 28);
        int32_t alt = rdS32(p + 36);
        alt = alt >= 0 ? (alt + 500) / 1000 : (alt - 500) / 1000;
        if (alt > 32767) alt = 32767;
        if (alt < -32768) alt = -32768;
        uint32_t acc = (s_hAcc + 500) / 1000;
        if (acc < 1) acc = 1;
        if (acc > 255) acc = 255;
        bool haveTime = (p[11] & 0x03) == 0x03;
        uint32_t epoch = 0;
        if (haveTime) epoch = Gnss::toEpoch(rd16(p + 4), p[6], p[7], p[8], p[9], p[10]);
        Gnss::applyUbxFix(lat, lon, (int16_t)alt, (uint8_t)acc, s_ubxUsed, epoch, haveTime, nowMs);
    }
}

void onUbx(uint8_t cls, uint8_t id, const uint8_t* p, uint16_t len, uint32_t nowMs) {
    if (cls != 0x01) return;
    if (id == 0x07) onPvt(p, len, nowMs);
    else if (id == 0x43) onSig(p, len);
}

void ckAdd(uint8_t b) {
    s_ckA = (uint8_t)(s_ckA + b);
    s_ckB = (uint8_t)(s_ckB + s_ckA);
}

uint8_t max8(uint8_t a, uint8_t b) { return a > b ? a : b; }

void rebuild() {
    uint8_t named[N_COUNT] = {};
    uint8_t bands = s_ubxBands, cons = s_ubxCons;
    for (int i = 0; i < SLOT_N; i++) {
        const Slot& s = s_slot[i];
        if (!s.used) continue;
        bands = (uint8_t)(bands | s.band);
        cons = (uint8_t)(cons | s.con);
        if (s.named && s.named < N_COUNT) named[s.named] = max8(named[s.named], s.heard);
    }
    s_pub = Signals();
    s_pub.gpsL1 = max8(named[N_GPSL1], s_ubxGpsL1);
    s_pub.gpsL5 = max8(named[N_GPSL5], s_ubxGpsL5);
    s_pub.galE1 = max8(named[N_GALE1], s_ubxGalE1);
    s_pub.galE5a = max8(named[N_GALE5A], s_ubxGalE5a);
    s_pub.bdsB1 = max8(named[N_BDSB1], s_ubxBdsB1);
    s_pub.bdsB2a = max8(named[N_BDSB2A], s_ubxBdsB2a);
    s_pub.bands = bands;
    s_pub.constellations = cons;
    s_pub.nmeaQuality = s_nmeaQ;
    s_pub.ubxFix = s_ubxFix;
    s_pub.used = s_haveUbx ? s_ubxUsed : s_nmeaUsed;
    s_pub.gnssFixOk = s_fixOk;
    s_pub.diffSoln = s_diff;
    s_pub.carrSoln = s_carr;
    s_pub.dualFreqIono = s_dual;
    s_pub.hAccMm = s_hAcc;
}

const char* conName(uint8_t bit) {
    if (bit == CON_GPS) return "GPS";
    if (bit == CON_GAL) return "GAL";
    if (bit == CON_BDS) return "BDS";
    if (bit == CON_GLO) return "GLO";
    if (bit == CON_QZSS) return "QZSS";
    return "";
}

void writeBands(char* out, size_t n, uint8_t bands) {
    if ((bands & BAND_L1) && (bands & BAND_L5)) snprintf(out, n, "L1+L5");
    else if (bands & BAND_L5) snprintf(out, n, "L5");
    else if (bands & BAND_L1) snprintf(out, n, "L1");
    else snprintf(out, n, "none");
}

void writeCons(char* out, size_t n, uint8_t cons) {
    out[0] = 0;
    size_t used = 0;
    const uint8_t order[] = { CON_GPS, CON_GAL, CON_BDS, CON_GLO, CON_QZSS };
    for (uint8_t bit : order) {
        if (!(cons & bit)) continue;
        const char* name = conName(bit);
        const size_t ln = strlen(name);
        if (used && used + 1 < n) out[used++] = '+';
        if (used + ln >= n) break;
        memcpy(out + used, name, ln);
        used += ln;
        out[used] = 0;
    }
    if (!used) snprintf(out, n, "none");
}

void writeFix(char* out, size_t n, const Signals& s) {
    if (s.ubxFix == 1) snprintf(out, n, "DR");
    else if (s.ubxFix == 2) snprintf(out, n, "2D");
    else if (s.ubxFix == 3) snprintf(out, n, "3D");
    else if (s.ubxFix == 4) snprintf(out, n, "GNSS+DR");
    else if (s.ubxFix == 5) snprintf(out, n, "TIME");
    else if (s.nmeaQuality > 0) snprintf(out, n, "q%u", s.nmeaQuality);
    else snprintf(out, n, "nofix");
}

// CFG-VALSET keys. L1/L5 ids are the ones in the u-blox F10 SPG 6.00 interface
// description; the L2/E5b/B2 ids are the same generation's published keys.
constexpr uint32_t K_GPS_ENA = 0x1031001f, K_GPS_L1 = 0x10310001, K_GPS_L5 = 0x10310004;
constexpr uint32_t K_GPS_L2 = 0x10310003;
constexpr uint32_t K_GAL_ENA = 0x10310021, K_GAL_E1 = 0x10310007, K_GAL_E5A = 0x10310009;
constexpr uint32_t K_GAL_E5B = 0x1031000a;
constexpr uint32_t K_BDS_ENA = 0x10310022, K_BDS_B1 = 0x1031000d, K_BDS_B1C = 0x1031000f;
constexpr uint32_t K_BDS_B2A = 0x10310028, K_BDS_B2 = 0x1031000e;
constexpr uint32_t K_NMEA_VER = 0x20930001;
constexpr uint32_t K_PVT_UART = 0x20910007, K_SIG_UART = 0x20910346;
constexpr uint32_t K_PVT_I2C  = 0x20910006, K_SIG_I2C  = 0x20910345;
constexpr uint32_t K_PVT_SPI  = 0x2091000a, K_SIG_SPI  = 0x20910349;

struct Item { uint32_t key; uint8_t val; };

struct W {
    uint8_t* p;
    size_t   n, cap;
    bool     overflow;
};

void addB(W& w, uint8_t b) {
    if (w.n < w.cap) w.p[w.n] = b;
    else w.overflow = true;
    w.n++;
}

void addUbx(W& w, uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
    addB(w, 0xB5); addB(w, 0x62); addB(w, cls); addB(w, id);
    addB(w, (uint8_t)len); addB(w, (uint8_t)(len >> 8));
    uint8_t a = 0, b = 0;
    auto mix = [&](uint8_t v) { a = (uint8_t)(a + v); b = (uint8_t)(b + a); };
    mix(cls); mix(id); mix((uint8_t)len); mix((uint8_t)(len >> 8));
    for (uint16_t i = 0; i < len; i++) { addB(w, payload[i]); mix(payload[i]); }
    addB(w, a); addB(w, b);
}

void valset(W& w, const Item* items, int n) {
    uint8_t payload[4 + 5 * 12];
    if (n > 12) n = 12;
    payload[0] = 0x00; // version
    payload[1] = 0x01; // RAM only
    payload[2] = 0; payload[3] = 0;
    int o = 4;
    for (int i = 0; i < n; i++) {
        const uint32_t k = items[i].key;
        payload[o++] = (uint8_t)k;
        payload[o++] = (uint8_t)(k >> 8);
        payload[o++] = (uint8_t)(k >> 16);
        payload[o++] = (uint8_t)(k >> 24);
        payload[o++] = items[i].val;
    }
    addUbx(w, 0x06, 0x8A, payload, (uint16_t)o);
}

void ratesFor(Bus bus, uint32_t& pvt, uint32_t& sig) {
    if (bus == Bus::I2c) { pvt = K_PVT_I2C; sig = K_SIG_I2C; }
    else if (bus == Bus::Spi) { pvt = K_PVT_SPI; sig = K_SIG_SPI; }
    else { pvt = K_PVT_UART; sig = K_SIG_UART; }
}

void addNmea(W& w, const char* body) {
    uint8_t sum = 0;
    for (const char* p = body; *p; p++) sum ^= (uint8_t)*p;
    char line[96];
    const int n = snprintf(line, sizeof line, "$%s*%02X\r\n", body, sum);
    if (n < 0) { w.overflow = true; return; }
    for (int i = 0; i < n; i++) addB(w, (uint8_t)line[i]);
}

}  // namespace

int hexSignal(const char* s) {
    if (!s || !s[0]) return -1;
    int v = 0, n = 0;
    for (const char* p = s; *p && n < 2; p++, n++) {
        int d;
        if (*p >= '0' && *p <= '9') d = *p - '0';
        else if (*p >= 'A' && *p <= 'F') d = *p - 'A' + 10;
        else if (*p >= 'a' && *p <= 'f') d = *p - 'a' + 10;
        else return -1;
        v = v * 16 + d;
    }
    if (s[n] != 0) return -1;
    return v;
}

bool feedByte(uint8_t b, uint32_t nowMs) {
    switch (s_st) {
    case ST_IDLE:
        if (b == 0xB5) { s_st = ST_B5; return true; }
        return false;
    case ST_B5:
        if (b == 0x62) { s_st = ST_CLS; s_ckA = s_ckB = 0; return true; }
        if (b == 0xB5) return true;
        s_st = ST_IDLE;
        return false;
    case ST_CLS: s_cls = b; ckAdd(b); s_st = ST_ID; return true;
    case ST_ID:  s_id = b;  ckAdd(b); s_st = ST_LEN0; return true;
    case ST_LEN0: s_len = b; ckAdd(b); s_st = ST_LEN1; return true;
    case ST_LEN1:
        s_len = (uint16_t)(s_len | ((uint16_t)b << 8));
        ckAdd(b);
        if (s_len > sizeof s_pay) { s_drop = (uint16_t)(s_len + 2); s_st = ST_DROP; return true; }
        s_got = 0;
        s_st = s_len ? ST_PAY : ST_CKA;
        return true;
    case ST_PAY:
        s_pay[s_got++] = b;
        ckAdd(b);
        if (s_got >= s_len) s_st = ST_CKA;
        return true;
    case ST_CKA: s_gotA = b; s_st = ST_CKB; return true;
    case ST_CKB:
        s_st = ST_IDLE;
        if (b == s_ckB && s_gotA == s_ckA) { s_ubxGood++; onUbx(s_cls, s_id, s_pay, s_len, nowMs); }
        else s_ubxBad++;
        return true;
    case ST_DROP:
        if (s_drop) s_drop--;
        if (!s_drop) { s_st = ST_IDLE; s_ubxBad++; }
        return true;
    }
    s_st = ST_IDLE;
    return false;
}

void noteNmeaGsv(const char* talker, int sig, uint8_t heardMsg, uint8_t inView,
                 int msgNum, int msgTotal) {
    if (!talker || !talker[0] || !talker[1] || sig <= 0) return;
    uint8_t band = 0, con = 0, named = N_NONE;
    classifyNmea(talker, sig, band, con, named);
    if (!band && !con) return;
    Slot* s = findSlot(talker, sig, true);
    if (!s) return;
    s->band = band; s->con = con; s->named = named;
    if (msgNum == 1) s->heardNow = 0;
    const unsigned h = (unsigned)s->heardNow + heardMsg;
    s->heardNow = h > 255 ? 255 : (uint8_t)h;
    if (msgTotal > 0 && msgNum == msgTotal) {
        s->heard = s->heardNow;
        s->view = inView;
    }
}

void noteNmeaQuality(int quality, int used) {
    if (quality < 0) quality = 0;
    if (quality > 255) quality = 255;
    if (used < 0) used = 0;
    if (used > 255) used = 255;
    s_nmeaQ = (uint8_t)quality;
    s_nmeaUsed = (uint8_t)used;
}

bool talkerSky(const char* talker, uint8_t& view, uint8_t& heard) {
    if (!talker || !talker[0]) return false;
    bool any = false;
    uint8_t v = 0, h = 0;
    for (int i = 0; i < SLOT_N; i++) {
        const Slot& s = s_slot[i];
        if (!s.used || s.talker[0] != talker[0] || s.talker[1] != talker[1]) continue;
        if (!s.band && !s.con) continue;
        any = true;
        v = max8(v, s.view);
        h = max8(h, s.heard);
    }
    if (!any) return false;
    view = v; heard = h;
    return true;
}

void reset() {
    for (int i = 0; i < SLOT_N; i++) s_slot[i] = Slot();
    s_ubxGpsL1 = s_ubxGpsL5 = s_ubxGalE1 = s_ubxGalE5a = 0;
    s_ubxBdsB1 = s_ubxBdsB2a = 0;
    s_ubxBands = s_ubxCons = 0;
    s_nmeaQ = s_nmeaUsed = 0;
    s_ubxFix = s_carr = s_ubxUsed = 0;
    s_fixOk = s_diff = s_dual = s_haveUbx = false;
    s_hAcc = 0;
    s_ubxGood = s_ubxBad = 0;
    s_st = ST_IDLE;
    s_len = s_got = s_drop = 0;
    s_pub = Signals();
}

const Signals& signals() { rebuild(); return s_pub; }

const char* bandTag() {
    const uint8_t b = signals().bands;
    if ((b & BAND_L1) && (b & BAND_L5)) return " L1+L5";
    if (b & BAND_L5) return " L5";
    if (b & BAND_L1) return " L1";
    return "";
}

void format(char* buf, size_t n) {
    if (!buf || !n) return;
    const Signals& s = signals();
    char bands[8], fix[12], cons[28];
    writeBands(bands, sizeof bands, s.bands);
    writeFix(fix, sizeof fix, s);
    writeCons(cons, sizeof cons, s.constellations);
    if (!strcmp(bands, "none") && !strcmp(fix, "nofix") && !strcmp(cons, "none")) {
        snprintf(buf, n, "none");
        return;
    }
    snprintf(buf, n, "%s %s %s", bands, fix, cons);
}

int logColumns(char* buf, size_t n) {
    if (!buf || !n) return 0;
    const Signals& s = signals();
    char bands[8], fix[12], cons[28];
    writeBands(bands, sizeof bands, s.bands);
    writeFix(fix, sizeof fix, s);
    writeCons(cons, sizeof cons, s.constellations);
    return snprintf(buf, n, ",%s,%s,%s,%u,%lu,%u",
                    fix, bands, cons, s.nmeaQuality,
                    (unsigned long)s.hAccMm, s.dualFreqIono ? 1u : 0u);
}

const char* profileName(Profile p) {
    switch (p) {
    case Profile::UbloxF9:      return "u-blox F9";
    case Profile::UbloxM10L5:   return "u-blox M10-L5";
    case Profile::UbloxZedx20p: return "u-blox ZED-X20P";
    case Profile::QuectelLc29h: return "Quectel LC29H";
    }
    return "unknown";
}

size_t config(Profile p, Bus bus, uint8_t* out, size_t cap) {
    if (!out || !cap) return 0;
    W w{ out, 0, cap, false };
    if (p == Profile::QuectelLc29h) {
        // GPS, Galileo, BeiDou and QZSS on; GLONASS off (no L5); NavIC off.
        // LC29H dual-band parts track L1+L5 for those constellations by default.
        // PQTM is the other command class on newer LC29H firmware; a module
        // that only speaks PAIR ignores it.
        addNmea(w, "PAIR066,1,0,1,1,1,0");
        addNmea(w, "PAIR062,0,1"); // GGA
        addNmea(w, "PAIR062,3,1"); // GSV
        addNmea(w, "PAIR062,4,1"); // RMC
        addNmea(w, "PQTMCFGCNST,W,1,0,1,1,1,0");
    } else if (p == Profile::UbloxF9 || p == Profile::UbloxM10L5 || p == Profile::UbloxZedx20p) {
        uint32_t pvt = 0, sig = 0;
        ratesFor(bus, pvt, sig);
        const Item core[] = {
            { K_GPS_ENA, 1 }, { K_GPS_L1, 1 },
            { K_GAL_ENA, 1 }, { K_GAL_E1, 1 },
            { K_BDS_ENA, 1 }, { K_BDS_B1, 1 },
            { K_NMEA_VER, 42 },
            { pvt, 1 }, { sig, 1 },
        };
        const Item l5[] = {
            { K_GPS_L5, 1 }, { K_GAL_E5A, 1 }, { K_BDS_B1C, 1 }, { K_BDS_B2A, 1 },
        };
        const Item l2[] = {
            { K_GPS_L2, 1 }, { K_GAL_E5B, 1 }, { K_BDS_B2, 1 },
        };
        // Each group is its own frame. A module that does not know a later
        // key NAKs that frame and keeps the earlier one.
        valset(w, core, (int)(sizeof core / sizeof core[0]));
        if (p == Profile::UbloxM10L5 || p == Profile::UbloxZedx20p) valset(w, l5, 4);
        if (p == Profile::UbloxF9 || p == Profile::UbloxZedx20p) valset(w, l2, 3);
        if (p == Profile::UbloxF9) valset(w, l5, 4);
    } else {
        return 0;
    }
    if (w.overflow || w.n > cap) return 0;
    return w.n;
}

uint32_t ubxOk()  { return s_ubxGood; }
uint32_t ubxBad() { return s_ubxBad; }

}  // namespace GnssL1L5
#endif
