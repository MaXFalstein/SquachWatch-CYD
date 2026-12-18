// The pod's pins. Empty on every other board: the decoders in
// supervisor_mspm0.cpp, host_handoff.cpp and pod_log.cpp are the part
// those builds still compile, and they have no pins.
#if defined(SIGNATURE27_P4_POD)

#include "signature27_port.h"
#include "signature27_p4_pod.h"
#include "signature27_dsi.h"
#include "supervisor_mspm0.h"
#include "tmag5273_knob.h"
#include "pod_log.h"
#include "host_handoff.h"
#include "clock.h"
#include "gnss.h"

#include <Arduino.h>
#include <SD_MMC.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/stat.h>

namespace {
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

struct Blob {
    uint8_t  kind;
    uint16_t len;
    uint8_t  data[640];
};
const int QN = 12;
Blob          s_q[QN];
int           s_qh = 0, s_qt = 0;
uint32_t      s_qDrop = 0;

bool enqueue(uint8_t kind, const uint8_t* p, uint16_t n) {
    if (!p || !n || n > sizeof s_q[0].data) return false;
    bool ok = false;
    portENTER_CRITICAL(&s_mux);
    const int next = (s_qh + 1) % QN;
    if (next != s_qt) {
        s_q[s_qh].kind = kind;
        s_q[s_qh].len = n;
        memcpy(s_q[s_qh].data, p, n);
        s_qh = next;
        ok = true;
    } else {
        s_qDrop++;
    }
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

bool dequeue(Blob& out) {
    bool ok = false;
    portENTER_CRITICAL(&s_mux);
    if (s_qt != s_qh) {
        out = s_q[s_qt];
        s_qt = (s_qt + 1) % QN;
        ok = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return ok;
}

bool          s_sd = false;
Handoff::MemCatalog s_mem;
MspM0::Parser s_superRx;
MspM0::Gauge  s_gauge;
bool          s_gaugeHave = false;
uint32_t      s_gaugeAt = 0;
uint8_t       s_superSeq = 1;
uint32_t      s_superPollAt = 0;
HardwareSerial s_super(3);
HardwareSerial s_gnss(2);
bool          s_superOn = false;
bool          s_gnssOn = false;
bool          s_knobOn = false;
int16_t       s_knobDeg = 0;
bool          s_knobHave = false;
int16_t       s_knobLeft = 0;
Sig27::KnobHook s_knobHook = nullptr;
uint32_t      s_knobAt = 0;
Handoff::Parser s_hand;
HardwareSerial* s_handPort = nullptr;
uint32_t      s_lastFixEpoch = 0;
int32_t       s_lastLat = 0, s_lastLon = 0;
char          s_gpxFoot[40];
size_t        s_gpxFootLen = 0;
uint32_t      s_saidDrop = 0;

const char* pathFor(uint8_t kind) {
    switch (kind) {
    case PodLog::WIFI_PCAP: return "/sd/sig27/wifi.pcap";
    case PodLog::BLE_PCAP:  return "/sd/sig27/ble.pcap";
    case PodLog::GNSS_GPX:  return "/sd/sig27/track.gpx";
    case PodLog::GNSS_CSV:  return "/sd/sig27/track.csv";
    case PodLog::MESH_LOG:  return "/sd/sig27/mesh.log";
    default: return nullptr;
    }
}

uint32_t fileSize(int fd) {
    const off_t end = lseek(fd, 0, SEEK_END);
    return end < 0 ? 0 : (uint32_t)end;
}

void writeAll(int fd, const void* p, size_t n) {
    const uint8_t* b = (const uint8_t*)p;
    size_t off = 0;
    while (off < n) {
        const ssize_t w = ::write(fd, b + off, n - off);
        if (w <= 0) break;
        off += (size_t)w;
    }
}

bool memPut(uint8_t kind, const char* name, const uint8_t* p, size_t n, bool header, const uint8_t* hdr, size_t hdrLen) {
    if (header && hdr && hdrLen) {
        // append() creates the file. A second call grows it, so the header
        // goes in only while the name is still absent: size stays 0 until
        // the first successful append of the header itself.
        Handoff::Catalog cat;
        s_mem.bind(cat);
        bool exists = false;
        const int c = cat.count(cat.ctx);
        for (int i = 0; i < c; i++) {
            Handoff::CatEntry e;
            if (cat.at(cat.ctx, i, &e) && strcmp(e.name, name) == 0) { exists = e.size > 0; break; }
        }
        if (!exists && !s_mem.append(name, kind, hdr, hdrLen, 0)) return false;
    }
    return s_mem.append(name, kind, p, n, 0);
}

const char* baseName(uint8_t kind) {
    switch (kind) {
    case PodLog::WIFI_PCAP: return "wifi.pcap";
    case PodLog::BLE_PCAP:  return "ble.pcap";
    case PodLog::GNSS_GPX:  return "track.gpx";
    case PodLog::GNSS_CSV:  return "track.csv";
    case PodLog::MESH_LOG:  return "mesh.log";
    default: return nullptr;
    }
}

void storeBytes(uint8_t kind, const uint8_t* p, size_t n, bool withHeader, uint32_t linkType) {
    if (!p || !n) return;
    uint8_t hdr[24];
    size_t hdrLen = 0;
    if (withHeader) hdrLen = PodLog::pcapFileHeader(hdr, sizeof hdr, linkType);
    const char* name = baseName(kind);
    if (!s_sd) {
        memPut(kind, name, p, n, withHeader, hdr, hdrLen);
        return;
    }
    const char* path = pathFor(kind);
    if (!path) return;
    const int fd = ::open(path, O_RDWR | O_CREAT, 0644);
    if (fd < 0) return;
    const uint32_t sz = fileSize(fd);
    if (sz >= SIG27_CAP_MAX_BYTES) { ::close(fd); return; }
    if (withHeader && sz == 0) writeAll(fd, hdr, hdrLen);
    else lseek(fd, 0, SEEK_END);
    writeAll(fd, p, n);
    ::close(fd);
}

void storeGpx(const char* point, size_t n) {
    if (!point || !n || !s_gpxFootLen) return;
    if (!s_sd) {
        // No seek in the RAM catalog: header on the first point, then points,
        // and no closing tags. The card path below keeps a real footer.
        char hdr[160];
        const size_t hn = PodLog::gpxHeader(hdr, sizeof hdr);
        memPut(PodLog::GNSS_GPX, "track.gpx", (const uint8_t*)point, n, true, (const uint8_t*)hdr, hn);
        return;
    }
    const int fd = ::open("/sd/sig27/track.gpx", O_RDWR | O_CREAT, 0644);
    if (fd < 0) return;
    uint32_t sz = fileSize(fd);
    if (sz < s_gpxFootLen) {
        char hdr[160];
        const size_t hn = PodLog::gpxHeader(hdr, sizeof hdr);
        if (ftruncate(fd, 0) == 0) {
            lseek(fd, 0, SEEK_SET);
            writeAll(fd, hdr, hn);
            writeAll(fd, s_gpxFoot, s_gpxFootLen);
            sz = (uint32_t)(hn + s_gpxFootLen);
        }
    }
    if (sz >= s_gpxFootLen && sz < SIG27_CAP_MAX_BYTES) {
        lseek(fd, (off_t)(sz - s_gpxFootLen), SEEK_SET);
        writeAll(fd, point, n);
        writeAll(fd, s_gpxFoot, s_gpxFootLen);
    }
    ::close(fd);
}

void storeLine(uint8_t kind, const char* line, size_t n, const char* header) {
    if (!line || !n) return;
    const char* name = baseName(kind);
    if (!s_sd) {
        memPut(kind, name, (const uint8_t*)line, n, header != nullptr,
               (const uint8_t*)header, header ? strlen(header) : 0);
        return;
    }
    const char* path = pathFor(kind);
    const int fd = ::open(path, O_RDWR | O_CREAT, 0644);
    if (fd < 0) return;
    const uint32_t sz = fileSize(fd);
    if (sz >= SIG27_CAP_MAX_BYTES) { ::close(fd); return; }
    if (header && sz == 0) writeAll(fd, header, strlen(header));
    else lseek(fd, 0, SEEK_END);
    writeAll(fd, line, n);
    ::close(fd);
}

void drain();

bool gaugeFresh(uint32_t now) {
    return s_gaugeHave && (uint32_t)(now - s_gaugeAt) <= SIG27_SUPER_STALE_MS;
}

void takeGauge(const MspM0::Gauge& g, uint32_t now) {
    s_gauge = g;
    s_gaugeHave = true;
    s_gaugeAt = now ? now : 1;
}

void superPoll(uint32_t now) {
#if SIG27_FEAT_SUPERVISOR
    if (!s_superOn) return;
    if (s_superPollAt && (uint32_t)(now - s_superPollAt) < 2000) return;
    s_superPollAt = now ? now : 1;
#if SIG27_SUPER_USE_I2C
    uint8_t buf[MspM0::FRAME_MAX];
    size_t n = 0;
    Wire.beginTransmission(SIG27_SUPER_I2C_ADDR);
    Wire.write(MspM0::TYPE_GAUGE);
    if (Wire.endTransmission(false) == 0) {
        const uint8_t want = (uint8_t)(7 + MspM0::GAUGE_LEN);
        const uint8_t got = Wire.requestFrom((uint8_t)SIG27_SUPER_I2C_ADDR, want);
        while (Wire.available() && n < sizeof buf) buf[n++] = (uint8_t)Wire.read();
        (void)got;
    }
    uint8_t type = 0, seq = 0;
    MspM0::Gauge g;
    if (MspM0::decode(buf, n, &type, &seq, &g) && type == MspM0::TYPE_GAUGE) takeGauge(g, now);
#else
    uint8_t req[16];
    const size_t n = MspM0::encodeReq(req, sizeof req, s_superSeq++);
    if (n) s_super.write(req, n);
#endif
#else
    (void)now;
#endif
}

void superRead(uint32_t now) {
#if SIG27_FEAT_SUPERVISOR && !SIG27_SUPER_USE_I2C
    if (!s_superOn) return;
    while (s_super.available() > 0) {
        if (!s_superRx.feed((uint8_t)s_super.read())) continue;
        uint8_t type = 0, seq = 0;
        MspM0::Gauge g;
        if (!MspM0::decode(s_superRx.frame(), s_superRx.frameLen(), &type, &seq, &g)) continue;
        if (type == MspM0::TYPE_GAUGE) takeGauge(g, now);
    }
#else
    (void)now;
#endif
}

void knobPoll(uint32_t now) {
#if SIG27_FEAT_KNOB
    if (!s_knobOn) return;
    if (s_knobAt && (uint32_t)(now - s_knobAt) < 50) return;
    s_knobAt = now ? now : 1;
    Wire.beginTransmission(SIG27_KNOB_ADDR);
    Wire.write(Tmag5273::REG_ANGLE_MSB);
    if (Wire.endTransmission(false) != 0) return;
    if (Wire.requestFrom((uint8_t)SIG27_KNOB_ADDR, (uint8_t)2) != 2) return;
    const uint16_t raw = (uint16_t)((Wire.read() << 8) | Wire.read());
    const int16_t deg = Tmag5273::wholeDegrees(raw);
    const int16_t delta = s_knobHave ? Tmag5273::deltaDegrees(s_knobDeg, deg) : 0;
    s_knobDeg = deg;
    s_knobHave = true;
    int16_t left = 0;
    const int16_t steps = Tmag5273::stepsFromDelta((int16_t)(s_knobLeft + delta), 30, &left);
    s_knobLeft = left;
    if (s_knobHook && delta) s_knobHook(deg, delta, now);
    (void)steps;
#else
    (void)now;
#endif
}

void gnssPoll(uint32_t now) {
#if SIG27_FEAT_GNSS
    if (!s_gnssOn) return;
    while (s_gnss.available() > 0) Gnss::feed((char)s_gnss.read(), now);
    const Gnss::Fix& f = Gnss::fix();
    if (!f.valid) return;
    if (f.epoch == s_lastFixEpoch && f.lat7 == s_lastLat && f.lon7 == s_lastLon) return;
    s_lastFixEpoch = f.epoch;
    s_lastLat = f.lat7;
    s_lastLon = f.lon7;
    char line[180];
    const size_t cn = PodLog::csvPoint(line, sizeof line, f.lat7, f.lon7, f.altM, f.epoch);
    char hdr[32];
    const size_t hn = PodLog::csvHeader(hdr, sizeof hdr);
    hdr[hn] = 0;
    if (cn) storeLine(PodLog::GNSS_CSV, line, cn, hdr);
    const size_t gn = PodLog::gpxPoint(line, sizeof line, f.lat7, f.lon7, f.altM, f.epoch);
    if (gn) storeGpx(line, gn);
#else
    (void)now;
#endif
}

struct SdSnap {
    Handoff::CatEntry e[16];
    int n;
};
SdSnap s_snap;

uint8_t kindOfName(const char* name) {
    const size_t n = strlen(name);
    if (strncmp(name, "wifi", 4) == 0 && n >= 5 && strcmp(name + n - 5, ".pcap") == 0) return PodLog::WIFI_PCAP;
    if (strncmp(name, "ble", 3) == 0 && n >= 5 && strcmp(name + n - 5, ".pcap") == 0) return PodLog::BLE_PCAP;
    if (n >= 4 && strcmp(name + n - 4, ".gpx") == 0) return PodLog::GNSS_GPX;
    if (n >= 4 && strcmp(name + n - 4, ".csv") == 0) return PodLog::GNSS_CSV;
    if (n >= 4 && strcmp(name + n - 4, ".log") == 0) return PodLog::MESH_LOG;
    return 0xFF;
}

void refreshSnap() {
    s_snap.n = 0;
    DIR* d = opendir("/sd/sig27");
    if (!d) return;
    while (struct dirent* de = readdir(d)) {
        if (de->d_name[0] == '.') continue;
        if (!Handoff::nameOk(de->d_name)) continue;
        const uint8_t k = kindOfName(de->d_name);
        if (k == 0xFF) continue;
        if (s_snap.n >= (int)(sizeof s_snap.e / sizeof s_snap.e[0])) break;
        Handoff::CatEntry& e = s_snap.e[s_snap.n];
        memset(&e, 0, sizeof e);
        snprintf(e.name, sizeof e.name, "%s", de->d_name);
        e.kind = k;
        char path[80];
        snprintf(path, sizeof path, "/sd/sig27/%s", de->d_name);
        struct stat st;
        if (stat(path, &st) == 0) {
            e.size = (uint32_t)st.st_size;
            e.mtime = (uint32_t)st.st_mtime;
        }
        s_snap.n++;
    }
    closedir(d);
}

int sdCount(void*) { return s_snap.n; }
bool sdAt(void*, int index, Handoff::CatEntry* out) {
    if (index < 0 || index >= s_snap.n || !out) return false;
    *out = s_snap.e[index];
    return true;
}
int sdRead(void*, const char* name, uint32_t offset, uint8_t* dst, uint16_t max) {
    if (!Handoff::nameOk(name)) return -1;
    char path[80];
    snprintf(path, sizeof path, "/sd/sig27/%s", name);
    const int fd = ::open(path, O_RDONLY);
    if (fd < 0) return -1;
    if (lseek(fd, (off_t)offset, SEEK_SET) < 0) { ::close(fd); return -1; }
    const ssize_t r = ::read(fd, dst, max);
    ::close(fd);
    return r < 0 ? -1 : (int)r;
}
bool sdRemove(void*, const char* name) {
    if (!Handoff::nameOk(name)) return false;
    char path[80];
    snprintf(path, sizeof path, "/sd/sig27/%s", name);
    return ::unlink(path) == 0;
}

void handoffPoll() {
#if SIG27_FEAT_HANDOFF
    if (!s_handPort) return;
    while (s_handPort->available() > 0) {
        if (!s_hand.feed((uint8_t)s_handPort->read())) continue;
        uint8_t resp[Handoff::FRAME_MAX];
        size_t rn = 0;
        Handoff::Catalog cat;
        if (s_sd) {
            refreshSnap();
            cat.ctx = nullptr;
            cat.count = sdCount;
            cat.at = sdAt;
            cat.read = sdRead;
            cat.remove = sdRemove;
        } else {
            s_mem.bind(cat);
        }
        if (!Handoff::handle(s_hand.frame(), s_hand.frameLen(), resp, sizeof resp, &rn, cat, SIG27_HANDOFF_CHUNK))
            continue;
        if (rn) s_handPort->write(resp, rn);
    }
#endif
}

void drain() {
    Blob b;
    // A bounded pass: a busy channel must not hold the frame off the screen.
    for (int n = 0; n < 8 && dequeue(b); n++) {
        switch (b.kind) {
        case PodLog::WIFI_PCAP: storeBytes(PodLog::WIFI_PCAP, b.data, b.len, true, PodLog::LINK_IEEE802_11); break;
        case PodLog::BLE_PCAP:  storeBytes(PodLog::BLE_PCAP, b.data, b.len, true, PodLog::LINK_BTLE_PHDR); break;
        case PodLog::MESH_LOG:  storeLine(PodLog::MESH_LOG, (const char*)b.data, b.len, nullptr); break;
        default: break;
        }
    }
    if (s_qDrop != s_saidDrop) {
        Serial.printf("[sig27] capture ring dropped %lu\n", (unsigned long)s_qDrop);
        s_saidDrop = s_qDrop;
    }
}

bool i2cUp() {
#if SIG27_FEAT_KNOB || (SIG27_FEAT_SUPERVISOR && SIG27_SUPER_USE_I2C)
    Wire.begin(SIG27_I2C_SDA, SIG27_I2C_SCL);
    Wire.setClock(400000);
    return true;
#else
    return false;
#endif
}

}  // namespace

namespace Sig27 {

bool begin() {
    s_gpxFootLen = PodLog::gpxFooter(s_gpxFoot, sizeof s_gpxFoot);
    char line[180];
    Sig27Dsi::describe(line, sizeof line, Sig27Dsi::defaults());
    Serial.printf("[sig27] %s\n", line);
    Serial.println("[sig27] DSI scanout is not programmed (bring-up stub)");

#if SIG27_FEAT_SD
    SD_MMC.setPins(SIG27_SD_CLK, SIG27_SD_CMD, SIG27_SD_D0);
    s_sd = SD_MMC.begin("/sd", true, false, SDMMC_FREQ_DEFAULT, 5);
    if (s_sd) {
        mkdir("/sd/sig27", 0755);
        Serial.printf("[sig27] microSD mounted, captures in /sig27 (clk %d cmd %d d0 %d)\n",
                      SIG27_SD_CLK, SIG27_SD_CMD, SIG27_SD_D0);
    } else {
        Serial.println("[sig27] no microSD; captures stay in RAM until reboot");
    }
#endif

    const bool bus = i2cUp();
    (void)bus;
#if SIG27_FEAT_KNOB
    if (bus) {
        Wire.beginTransmission(SIG27_KNOB_ADDR);
        Wire.write(Tmag5273::REG_DEVICE_ID);
        uint8_t id = 0;
        if (Wire.endTransmission(false) == 0 &&
            Wire.requestFrom((uint8_t)SIG27_KNOB_ADDR, (uint8_t)1) == 1) {
            id = (uint8_t)Wire.read();
        }
        if (id == Tmag5273::DEVICE_ID_VALUE) {
            Wire.beginTransmission(SIG27_KNOB_ADDR);
            Wire.write(Tmag5273::REG_SENSOR_CONFIG_1);
            Wire.write(Tmag5273::CFG1_XY);
            const bool c1 = Wire.endTransmission() == 0;
            Wire.beginTransmission(SIG27_KNOB_ADDR);
            Wire.write(Tmag5273::REG_SENSOR_CONFIG_2);
            Wire.write(Tmag5273::CFG2_ANGLE_XY);
            const bool c2 = Wire.endTransmission() == 0;
            s_knobOn = c1 && c2;
        }
        Serial.printf("[sig27] TMAG5273 %s (id 0x%02X, addr 0x%02X)\n",
                      s_knobOn ? "up" : "not answering", id, SIG27_KNOB_ADDR);
    }
#endif

#if SIG27_FEAT_SUPERVISOR
#if SIG27_SUPER_USE_I2C
    s_superOn = bus;
    Serial.printf("[sig27] supervisor I2C addr 0x%02X %s\n", SIG27_SUPER_I2C_ADDR, s_superOn ? "on" : "off");
#else
    s_super.begin(SIG27_SUPER_UART_BAUD, SERIAL_8N1, SIG27_SUPER_UART_RX, SIG27_SUPER_UART_TX);
    s_superOn = true;
    Serial.printf("[sig27] supervisor UART tx %d rx %d %lu\n",
                  SIG27_SUPER_UART_TX, SIG27_SUPER_UART_RX, (unsigned long)SIG27_SUPER_UART_BAUD);
#endif
#endif

#if SIG27_FEAT_GNSS
    s_gnss.begin(SIG27_GNSS_BAUD, SERIAL_8N1, SIG27_GNSS_RX, SIG27_GNSS_TX);
    s_gnssOn = true;
    Serial.printf("[sig27] GNSS UART rx %d tx %d %lu\n", SIG27_GNSS_RX, SIG27_GNSS_TX, (unsigned long)SIG27_GNSS_BAUD);
#endif

#if SIG27_FEAT_HANDOFF
    Serial1.begin(SIG27_HANDOFF_BAUD, SERIAL_8N1, SIG27_HANDOFF_RX, SIG27_HANDOFF_TX);
    s_handPort = &Serial1;
#if SIG27_HANDOFF_ON_USB
    s_handPort = &Serial;
    Serial.println("[sig27] handoff on the USB console");
#else
    Serial.printf("[sig27] handoff UART tx %d rx %d %lu\n",
                  SIG27_HANDOFF_TX, SIG27_HANDOFF_RX, (unsigned long)SIG27_HANDOFF_BAUD);
#endif
#endif
    return true;
}

void tick(uint32_t nowMs) {
    superRead(nowMs);
    superPoll(nowMs);
    knobPoll(nowMs);
    gnssPoll(nowMs);
    drain();
    handoffPoll();
}

bool batteryState(uint8_t& pct, bool& charging) {
#if !SIG27_FEAT_SUPERVISOR
    (void)pct; (void)charging;
    return false;
#else
    if (!gaugeFresh(millis())) return false;
    if (!(s_gauge.flags & MspM0::F_PRESENT)) return false;
    if ((s_gauge.flags & MspM0::F_SOC_VALID) && s_gauge.soc <= 100) pct = s_gauge.soc;
    else pct = 0;
    charging = (s_gauge.flags & MspM0::F_CHARGING) != 0;
    return true;
#endif
}

void noteWifi(const uint8_t* frame, uint16_t len, uint16_t origLen, int8_t rssi, uint8_t channel) {
    (void)rssi;
    (void)channel;
    if (!frame || !len) return;
    uint8_t buf[640];
    const uint32_t sec = Clock::nowEpoch() ? Clock::nowEpoch() : millis() / 1000u;
    const size_t n = PodLog::pcapPacket(buf, sizeof buf, sec, (millis() % 1000u) * 1000u, frame, len, origLen ? origLen : len);
    if (n) enqueue(PodLog::WIFI_PCAP, buf, (uint16_t)n);
}

void noteBle(const uint8_t* payload, uint16_t len, int8_t rssi) {
    uint8_t body[640];
    const size_t bn = PodLog::btlePhdr(body, sizeof body, 37, rssi, payload, len);
    if (!bn) return;
    uint8_t buf[660];
    const uint32_t sec = Clock::nowEpoch() ? Clock::nowEpoch() : millis() / 1000u;
    const size_t n = PodLog::pcapPacket(buf, sizeof buf, sec, (millis() % 1000u) * 1000u, body, (uint16_t)bn, (uint16_t)bn);
    if (n && n <= 640) enqueue(PodLog::BLE_PCAP, buf, (uint16_t)n);
}

void noteMesh(const char* sender, const char* text, int16_t rssi) {
    char line[220];
    const size_t n = PodLog::meshLine(line, sizeof line, Clock::nowEpoch(), rssi, sender, text);
    if (n && n <= 640) enqueue(PodLog::MESH_LOG, (const uint8_t*)line, (uint16_t)n);
}

void setKnobHook(KnobHook fn) { s_knobHook = fn; }

}  // namespace Sig27

void boardBatteryLine(char* out, size_t n) {
    MspM0::formatLine(out, n, s_gaugeHave ? &s_gauge : nullptr, gaugeFresh(millis()));
}

#endif  // SIGNATURE27_P4_POD
