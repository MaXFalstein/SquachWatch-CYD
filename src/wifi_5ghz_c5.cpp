// 5 GHz catalog, slice planner, and the companion frame pipe.
// The esp_wifi and UART/SPI pieces compile only for a device build that
// asked for them (-DWIFI_5GHZ_ESP32_C5=1). Every other board still compiles
// this file; nothing in it runs unless DetectionEngine calls begin()/poll().
#include "wifi_5ghz_c5.h"
#include <string.h>

#if ENABLE_IEEE802154
#include "ieee802154_scanner.h"
#endif

#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
#include <Arduino.h>
#include <SPI.h>
#if defined(CONFIG_IDF_TARGET_ESP32C5)
#include <esp_wifi.h>
#define SQW_C5_LOCAL_RADIO 1
#endif
#endif

namespace Wifi5C5 {

static const ChanInfo kCat[kCatalog] = {
    { 36, 5180, 1, 0, 0,  1 }, { 40, 5200, 1, 0, 0,  2 },
    { 44, 5220, 1, 0, 0,  3 }, { 48, 5240, 1, 0, 0,  4 },
    { 52, 5260, 2, 1, 0,  5 }, { 56, 5280, 2, 1, 0,  6 },
    { 60, 5300, 2, 1, 0,  7 }, { 64, 5320, 2, 1, 0,  8 },
    { 100, 5500, 3, 1, 0,  9 }, { 104, 5520, 3, 1, 0, 10 },
    { 108, 5540, 3, 1, 0, 11 }, { 112, 5560, 3, 1, 0, 12 },
    { 116, 5580, 3, 1, 0, 13 }, { 120, 5600, 3, 1, 0, 14 },
    { 124, 5620, 3, 1, 0, 15 }, { 128, 5640, 3, 1, 0, 16 },
    { 132, 5660, 3, 1, 0, 17 }, { 136, 5680, 3, 1, 0, 18 },
    { 140, 5700, 3, 1, 0, 19 }, { 144, 5720, 3, 1, 0, 20 },
    { 149, 5745, 4, 0, 0, 21 }, { 153, 5765, 4, 0, 0, 22 },
    { 157, 5785, 4, 0, 0, 23 }, { 161, 5805, 4, 0, 0, 24 },
    { 165, 5825, 4, 0, 1, 25 }, { 169, 5845, 4, 0, 1, 26 },
    { 173, 5865, 4, 0, 1, 27 }, { 177, 5885, 4, 0, 1, 28 },
};

// Bits 0..27 of the catalog. See the Domain comment for which set is which.
static uint32_t domainMask(Domain d) {
    const uint32_t low = 0x000000FFu;       // 36-64
    const uint32_t to140 = 0x0007FF00u;     // 100-140
    const uint32_t ch144 = 0x00080000u;     // 144
    const uint32_t srd = 0x01F00000u;       // 149-165
    const uint32_t ext = 0x0E000000u;       // 169-177
    switch (d) {
    case Domain::Fcc:     return low | to140 | ch144 | srd | ext;
    case Domain::Japan:   return low | to140 | ch144;
    case Domain::EtsiSrd: return low | to140 | srd;
    case Domain::Etsi:
    case Domain::World:
    default:              return low | to140;
    }
}

const ChanInfo* catalog() { return kCat; }

const ChanInfo* find(uint8_t channel) {
    for (uint8_t i = 0; i < kCatalog; i++) if (kCat[i].channel == channel) return &kCat[i];
    return 0;
}

uint8_t channelForBit(uint8_t idfBit) {
    if (idfBit < 1 || idfBit > kCatalog) return 0;
    return kCat[idfBit - 1].channel;
}

bool channelAllowed(Domain d, uint8_t channel) {
    const ChanInfo* c = find(channel);
    if (!c) return false;
    return (domainMask(d) & (1u << (c->idfBit - 1))) != 0;
}

uint8_t allowedCount(Domain d) {
    uint32_t m = domainMask(d);
    uint8_t n = 0;
    while (m) { n = (uint8_t)(n + (m & 1u)); m >>= 1; }
    return n;
}

uint8_t fillAllowed(Domain d, uint8_t* out, uint8_t cap) {
    uint8_t n = 0;
    if (!out) return allowedCount(d);
    for (uint8_t i = 0; i < kCatalog && n < cap; i++)
        if (channelAllowed(d, kCat[i].channel)) out[n++] = kCat[i].channel;
    return n;
}

const char* domainName(Domain d) {
    switch (d) {
    case Domain::Fcc:     return "fcc";
    case Domain::Etsi:    return "etsi";
    case Domain::EtsiSrd: return "etsi-srd";
    case Domain::Japan:   return "japan";
    case Domain::World:
    default:              return "world";
    }
}

const char* uniiName(uint8_t unii) {
    switch (unii) {
    case 1:  return "UNII-1";
    case 2:  return "UNII-2";
    case 3:  return "UNII-2e";
    case 4:  return "UNII-3";
    default: return "?";
    }
}

HopPlan::HopPlan() : _domain(Domain::World), _len(0), _pos(0), _next(1) {
    memset(_radio, 0, sizeof _radio);
    memset(_rate, 0, sizeof _rate);
    memset(_slice, 0, sizeof _slice);
    for (uint8_t b = 1; b <= 28; b++) _radio[b] = 1;
}

void HopPlan::setDomain(Domain d) {
    _domain = (d < Domain::Count) ? d : Domain::World;
}

void HopPlan::setRadioBit(uint8_t idfBit, bool accepted) {
    if (idfBit >= 1 && idfBit <= 28) _radio[idfBit] = accepted ? 1 : 0;
}

bool HopPlan::bitOk(uint8_t idfBit) const {
    if (idfBit < 1 || idfBit > 28 || !_radio[idfBit]) return false;
    return channelAllowed(_domain, channelForBit(idfBit));
}

void HopPlan::noteVisit(uint8_t channel, uint16_t frames, uint32_t spentMs, uint16_t dwellMs) {
    const ChanInfo* c = find(channel);
    if (!c) return;
    // A visit that ran long (the loop was held, the radio was resting) is
    // not a fair rate. Same bound as detection.cpp's hop.
    const uint32_t limit = (uint32_t)dwellMs * 2u + 200u;
    if (spentMs == 0 || spentMs > limit) return;
    uint32_t rate = (uint32_t)frames * 16000u / spentMs;
    if (rate > 0xFFFFu) rate = 0xFFFFu;
    uint32_t sm = ((uint32_t)_rate[c->idfBit] * 3u + rate) / 4u;
    if (sm < 4u) sm = 0;
    _rate[c->idfBit] = (uint16_t)sm;
}

uint16_t HopPlan::rate16(uint8_t channel) const {
    const ChanInfo* c = find(channel);
    return c ? _rate[c->idfBit] : 0;
}

uint8_t HopPlan::buildSlice() {
    _len = 0;
    _pos = 0;
    uint16_t budget = kSliceMs;
    for (uint8_t b = 1; b <= 28 && budget >= kBusyMs; b++) {
        if (!bitOk(b) || !_rate[b]) continue;
        _slice[_len++] = channelForBit(b);
        budget = (uint16_t)(budget - kBusyMs);
    }
    for (uint8_t k = 0, tried = 0; k < 2 && tried < 28 && budget >= kQuietMs; tried++) {
        const uint8_t b = _next;
        _next = (uint8_t)(_next % 28 + 1);
        if (!bitOk(b) || _rate[b]) continue;
        _slice[_len++] = channelForBit(b);
        budget = (uint16_t)(budget - kQuietMs);
        k++;
    }
    return _len;
}

uint8_t HopPlan::sliceAt(uint8_t i) const { return (i < _len) ? _slice[i] : 0; }

uint16_t HopPlan::dwellAt(uint8_t i) const {
    if (i >= _len) return 0;
    const ChanInfo* c = find(_slice[i]);
    if (!c) return kQuietMs;
    return _rate[c->idfBit] ? kBusyMs : kQuietMs;
}

uint8_t HopPlan::current() const { return (_pos < _len) ? _slice[_pos] : 0; }
uint16_t HopPlan::dwellMs() const { return dwellAt(_pos); }

bool HopPlan::advance() {
    if (_pos >= _len) return false;
    if (++_pos >= _len) { _len = 0; _pos = 0; return false; }
    return true;
}

uint16_t FrameCodec::crc16(const uint8_t* p, unsigned n) {
    uint16_t crc = 0xFFFFu;
    for (unsigned i = 0; i < n; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

unsigned FrameCodec::encode(uint8_t cmd, const uint8_t* payload, uint8_t n,
                            uint8_t* out, unsigned cap) {
    if (!out || n > kPayloadMax || cap < (unsigned)n + 7u) return 0;
    out[0] = 0xA5; out[1] = 0x5A; out[2] = 1; out[3] = cmd; out[4] = n;
    if (n && payload) memcpy(out + 5, payload, n);
    else if (n) memset(out + 5, 0, n);
    const uint16_t c = crc16(out + 2, (unsigned)n + 3u);
    out[5 + n] = (uint8_t)(c & 0xFF);
    out[6 + n] = (uint8_t)(c >> 8);
    return (unsigned)n + 7u;
}

void FrameCodec::reset() { _st = 0; _cmd = 0; _len = 0; _got = 0; _crc0 = 0; }

bool FrameCodec::feed(uint8_t b, Msg& out) {
    // 0 magic0, 1 magic1, 2 ver, 3 cmd, 4 len, 5 payload, 6 crc lo, 7 crc hi
    switch (_st) {
    case 0: _st = (b == 0xA5) ? 1 : 0; return false;
    case 1:
        if (b == 0x5A) { _st = 2; return false; }
        _st = (b == 0xA5) ? 1 : 0;
        return false;
    case 2:
        if (b != 1) { _st = (b == 0xA5) ? 1 : 0; return false; }
        _st = 3; return false;
    case 3: _cmd = b; _st = 4; return false;
    case 4:
        _len = b; _got = 0;
        if (_len > kPayloadMax) { _st = 0; return false; }
        _st = _len ? 5 : 6;
        return false;
    case 5:
        _pay[_got++] = b;
        if (_got >= _len) _st = 6;
        return false;
    case 6: _crc0 = b; _st = 7; return false;
    default: break;
    }
    uint8_t body[3 + kPayloadMax];
    body[0] = 1; body[1] = _cmd; body[2] = _len;
    if (_len) memcpy(body + 3, _pay, _len);
    const uint16_t want = crc16(body, (unsigned)_len + 3u);
    const uint16_t got = (uint16_t)(_crc0 | ((uint16_t)b << 8));
    _st = 0;
    if (want != got) {
        if (b == 0xA5) _st = 1;
        return false;
    }
    out.cmd = _cmd;
    out.len = _len;
    if (_len) memcpy(out.payload, _pay, _len);
    return true;
}

static HopPlan& livePlan() {
    static HopPlan p;
    return p;
}

static FrameCodec s_codec;
static BytePipe   s_pipe;
static bool       s_pipeOn = false;
// Bytes a SPI transfer clocked back in, drained by the next poll(). Kept
// off the codec so a reply cannot re-enter the command handler mid-write.
static uint8_t    s_stash[96];
static uint8_t    s_stashN = 0;
static Transport  s_kind = Transport::Off;
static bool       s_hwReady = false;
static bool       s_sniff = false;
static uint8_t    s_tuned = 0;
static TransportPins s_pins;
static bool       s_begun = false;

#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
static bool s_uartOn = false;
static bool s_spiOn = false;
#endif

const char* roleName() {
#if SQW_C5_LOCAL_RADIO
    return "local";
#elif WIFI_5GHZ_ESP32_C5
    return "host";
#else
    return "tables";
#endif
}

Domain domain() { return livePlan().domain(); }
void setDomain(Domain d) { livePlan().setDomain(d); }
uint8_t tunedChannel() { return s_tuned; }
bool sniffing() { return s_sniff; }
Transport transport() { return s_kind; }
bool transportReady() { return s_hwReady || s_pipeOn; }

void attachPipe(const BytePipe* pipe) {
    if (!pipe || (!pipe->read && !pipe->write)) { s_pipeOn = false; s_pipe.read = 0; s_pipe.write = 0; s_pipe.user = 0; return; }
    s_pipe = *pipe;
    s_pipeOn = true;
}

#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
static void stashByte(uint8_t b) {
    if (s_stashN < sizeof s_stash) s_stash[s_stashN++] = b;
}
#endif

static int pullBytes(uint8_t* dst, int cap) {
    if (cap <= 0) return 0;
    if (s_stashN) {
        int n = s_stashN < (uint8_t)cap ? s_stashN : cap;
        memcpy(dst, s_stash, (size_t)n);
        memmove(s_stash, s_stash + n, (size_t)(s_stashN - n));
        s_stashN = (uint8_t)(s_stashN - n);
        return n;
    }
    if (s_pipeOn && s_pipe.read) return s_pipe.read(dst, cap, s_pipe.user);
#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
    if (s_uartOn) {
        int n = 0;
        while (n < cap && Serial1.available()) dst[n++] = (uint8_t)Serial1.read();
        return n;
    }
#endif
    return 0;
}

static int pushBytes(const uint8_t* src, int n) {
    if (n <= 0 || !src) return 0;
    if (s_pipeOn && s_pipe.write) return s_pipe.write(src, n, s_pipe.user);
#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
    if (s_uartOn) { Serial1.write(src, (size_t)n); return n; }
    if (s_spiOn) {
        if (s_pins.cs >= 0) digitalWrite(s_pins.cs, LOW);
        for (int i = 0; i < n; i++) stashByte(SPI.transfer(src[i]));
        if (s_pins.cs >= 0) digitalWrite(s_pins.cs, HIGH);
        return n;
    }
#endif
    return 0;
}

static void sendAck(uint8_t cmd, uint8_t status) {
    uint8_t pay[2] = { cmd, status };
    uint8_t wire[16];
    unsigned n = FrameCodec::encode((uint8_t)Cmd::Ack, pay, 2, wire, sizeof wire);
    if (n) pushBytes(wire, (int)n);
}

bool tuneChannel(uint8_t ch); // defined below, used by the command handler

static void handle(const Msg& m) {
    uint8_t status = 0;
    switch (m.cmd) {
    case (uint8_t)Cmd::Hello: {
        uint8_t acc[kCatalog];
        if (m.len >= 1 && m.payload[0] < (uint8_t)Domain::Count)
            livePlan().setDomain((Domain)m.payload[0]);
        status = probeLocal(acc, kCatalog, true);
        break;
    }
    case (uint8_t)Cmd::Sniff:
        s_sniff = m.len >= 1 && m.payload[0];
        status = s_sniff ? 1 : 0;
        break;
    case (uint8_t)Cmd::SetChannel:
        if (m.len < 1 || !tuneChannel(m.payload[0])) status = 0xFF;
        else status = 0;
        break;
    case (uint8_t)Cmd::Hop:
        if (m.len >= 1 && m.payload[0] < (uint8_t)Domain::Count)
            livePlan().setDomain((Domain)m.payload[0]);
        status = livePlan().buildSlice();
        // On a SquachWatch C5 the detector's own hop owns the radio. A
        // companion image (this flag, no SQW_WIFI_5G) applies the slice.
#if !SQW_WIFI_5G
        if (livePlan().current()) tuneChannel(livePlan().current());
#endif
        break;
    case (uint8_t)Cmd::IeeeOn:
#if ENABLE_IEEE802154
        if (m.len >= 1 && m.payload[0]) status = Ieee802154::radioStart() ? 1 : 0;
        else { Ieee802154::radioStop(); status = 0; }
#else
        status = 0;
#endif
        break;
    default:
        status = 0xFF;
        break;
    }
    sendAck(m.cmd, status);
}

bool begin() {
    if (s_begun) return true;
    s_begun = true;
    s_codec.reset();
#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
    Serial.printf("[radio] 5 GHz companion: role %s, domain %s, %u channels in the table\n",
                  roleName(), domainName(domain()), (unsigned)allowedCount(domain()));
#endif
    return true;
}

void poll(uint32_t nowMs) {
    (void)nowMs;
    // A few passes: a SPI reply is stashed while the ack is clocked out,
    // and the next pass is what decodes it. The cap is so a chatty peer
    // cannot hold the detector's loop.
    for (int spin = 0; spin < 4; spin++) {
        uint8_t buf[32];
        int n = pullBytes(buf, (int)sizeof buf);
#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
        // SPI is master-clocked: the slave can only talk while we clock.
        if (n == 0 && spin == 0 && s_spiOn && !s_pipeOn) {
            if (s_pins.cs >= 0) digitalWrite(s_pins.cs, LOW);
            for (int i = 0; i < (int)sizeof buf && i < 16; i++) stashByte(SPI.transfer(0));
            if (s_pins.cs >= 0) digitalWrite(s_pins.cs, HIGH);
            n = pullBytes(buf, (int)sizeof buf);
        }
#endif
        if (n <= 0) break;
        for (int i = 0; i < n; i++) {
            Msg m;
            if (s_codec.feed(buf[i], m)) handle(m);
        }
    }
#if !SQW_WIFI_5G && SQW_C5_LOCAL_RADIO
    // Companion firmware: walk the slice the last Hop built. A SquachWatch
    // image leaves this out and keeps detection.cpp's hop.
    static uint32_t hopped = 0;
    if (s_sniff && livePlan().current() && nowMs - hopped >= livePlan().dwellMs()) {
        const ChanInfo* c = find(livePlan().current());
        (void)c;
        hopped = nowMs;
        if (!livePlan().advance()) livePlan().buildSlice();
        if (livePlan().current()) tuneChannel(livePlan().current());
    }
#endif
}

bool startTransport(Transport kind, const TransportPins& pins) {
    if (kind == Transport::Off) { s_kind = Transport::Off; s_hwReady = false; return true; }
    if (kind == Transport::Uart && (pins.tx < 0 || pins.rx < 0)) return false;
    if (kind == Transport::Spi && (pins.sck < 0 || pins.mosi < 0)) return false;
    if (kind == Transport::Sdio && (pins.sdioClk < 0 || pins.sdioCmd < 0 || pins.sdioD0 < 0)) return false;
    s_pins = pins;
    s_kind = kind;
#if WIFI_5GHZ_ESP32_C5 && defined(ARDUINO)
    if (kind == Transport::Uart) {
        const uint32_t baud = pins.baud ? pins.baud : 921600;
        Serial1.begin(baud, SERIAL_8N1, pins.rx, pins.tx);
        s_uartOn = true;
        s_hwReady = true;
        Serial.printf("[radio] 5 GHz companion UART tx %d rx %d %lu\n", (int)pins.tx, (int)pins.rx, (unsigned long)baud);
        return true;
    }
    if (kind == Transport::Spi) {
        SPI.begin(pins.sck, pins.miso, pins.mosi, pins.cs);
        if (pins.cs >= 0) { pinMode(pins.cs, OUTPUT); digitalWrite(pins.cs, HIGH); }
        s_spiOn = true;
        s_hwReady = true;
        Serial.printf("[radio] 5 GHz companion SPI sck %d miso %d mosi %d cs %d\n",
                      (int)pins.sck, (int)pins.miso, (int)pins.mosi, (int)pins.cs);
        return true;
    }
    // SDIO is not driven here. The Tab5 already has an SDIO host
    // (tab5_radio.cpp, ESP-Hosted). This records the wiring and takes
    // bytes through attachPipe(), which is that host's receive path.
    s_hwReady = false;
    Serial.printf("[radio] 5 GHz companion SDIO clk %d cmd %d d0 %d (bytes via attachPipe)\n",
                  (int)pins.sdioClk, (int)pins.sdioCmd, (int)pins.sdioD0);
    return true;
#else
    // No driver in this build. SDIO still "starts": the pins are the
    // contract and the bytes arrive on the pipe. UART and SPI need a chip.
    s_hwReady = false;
    return kind == Transport::Sdio;
#endif
}

bool tuneChannel(uint8_t ch) {
    const bool band24 = ch >= 1 && ch <= 14;
    if (!band24 && !find(ch)) return false;
#if SQW_C5_LOCAL_RADIO
    if (esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE) != ESP_OK) return false;
#endif
    s_tuned = ch;
    return true;
}

uint8_t probeLocal(uint8_t* accepted, uint8_t cap, bool force) {
    if (!accepted || !cap) return 0;
#if SQW_C5_LOCAL_RADIO
#if SQW_WIFI_5G
    // detection.cpp already asked the radio, and it restored channel 1.
    // Probing again retunes every 5 GHz channel during a sweep. Only an
    // explicit host Hello (force) does that.
    if (!force) return 0;
#else
    (void)force;
#endif
    const esp_err_t be = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    uint8_t n = 0;
    for (uint8_t i = 0; i < kCatalog && n < cap; i++) {
        if (!channelAllowed(domain(), kCat[i].channel)) continue;
        const bool ok = (be == ESP_OK && esp_wifi_set_channel(kCat[i].channel, WIFI_SECOND_CHAN_NONE) == ESP_OK);
        livePlan().setRadioBit(kCat[i].idfBit, ok);
        if (ok) accepted[n++] = kCat[i].channel;
    }
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    s_tuned = 1;
    return n;
#else
    (void)force;
    return 0;
#endif
}

}  // namespace Wifi5C5
