#include "pod_log.h"
#include <stdio.h>
#include <string.h>

namespace PodLog {
namespace {

void put16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}
void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

void fmtDeg(char* out, size_t n, int32_t e7) {
    const bool neg = e7 < 0;
    uint32_t v;
    if (e7 < 0) {
        // Degrees times 1e7 fit well inside int32; this only guards the negate.
        v = (uint32_t)(-(int64_t)e7);
    } else {
        v = (uint32_t)e7;
    }
    snprintf(out, n, "%s%lu.%07lu", neg ? "-" : "",
             (unsigned long)(v / 10000000u), (unsigned long)(v % 10000000u));
}

char cleanChar(char c) {
    const unsigned char u = (unsigned char)c;
    if (u < 0x20 || u == 0x7F) return ' ';
    return c;
}

}  // namespace

size_t pcapFileHeader(uint8_t* dst, size_t cap, uint32_t linkType) {
    if (!dst || cap < 24) return 0;
    put32(dst + 0, 0xA1B2C3D4u);
    put16(dst + 4, 2);
    put16(dst + 6, 4);
    put32(dst + 8, 0);
    put32(dst + 12, 0);
    put32(dst + 16, 65535u);
    put32(dst + 20, linkType);
    return 24;
}

size_t pcapPacket(uint8_t* dst, size_t cap, uint32_t sec, uint32_t usec,
                  const uint8_t* data, uint16_t len, uint16_t origLen) {
    if (!dst || cap < (size_t)len + 16) return 0;
    if (len && !data) return 0;
    put32(dst + 0, sec);
    put32(dst + 4, usec);
    put32(dst + 8, len);
    put32(dst + 12, origLen);
    if (len) memcpy(dst + 16, data, len);
    return (size_t)len + 16;
}

size_t btlePhdr(uint8_t* dst, size_t cap, uint8_t channel, int8_t rssi,
                const uint8_t* payload, uint16_t len) {
    if (!dst || cap < (size_t)len + 10) return 0;
    if (len && !payload) return 0;
    dst[0] = channel;
    dst[1] = (uint8_t)rssi;
    dst[2] = 0;                 // noise, unknown
    dst[3] = 0;                 // access-address offenses
    put32(dst + 4, 0x8E89BED6u);
    put16(dst + 8, 0);          // flags
    if (len) memcpy(dst + 10, payload, len);
    return (size_t)len + 10;
}

size_t gpxHeader(char* dst, size_t cap) {
    static const char k[] =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<gpx version=\"1.1\" creator=\"SquachWatch-Sig27\">\n"
        "<trk><name>sig27</name><trkseg>\n";
    const size_t n = sizeof k - 1;
    if (!dst || cap < n + 1) return 0;
    memcpy(dst, k, n);
    dst[n] = 0;
    return n;
}

size_t gpxFooter(char* dst, size_t cap) {
    static const char k[] = "</trkseg></trk></gpx>\n";
    const size_t n = sizeof k - 1;
    if (!dst || cap < n + 1) return 0;
    memcpy(dst, k, n);
    dst[n] = 0;
    return n;
}

size_t gpxPoint(char* dst, size_t cap, int32_t lat7, int32_t lon7, int16_t altM, uint32_t epoch) {
    char lat[20], lon[20], iso[24];
    fmtDeg(lat, sizeof lat, lat7);
    fmtDeg(lon, sizeof lon, lon7);
    int wrote;
    if (epoch) {
        epochToIso(epoch, iso, sizeof iso);
        wrote = snprintf(dst, cap,
                         "<trkpt lat=\"%s\" lon=\"%s\"><ele>%d</ele><time>%s</time></trkpt>\n",
                         lat, lon, (int)altM, iso);
    } else {
        wrote = snprintf(dst, cap,
                         "<trkpt lat=\"%s\" lon=\"%s\"><ele>%d</ele></trkpt>\n",
                         lat, lon, (int)altM);
    }
    if (wrote < 0 || !dst || (size_t)wrote >= cap) return 0;
    return (size_t)wrote;
}

size_t csvHeader(char* dst, size_t cap) {
    static const char k[] = "time,lat,lon,alt_m\n";
    const size_t n = sizeof k - 1;
    if (!dst || cap < n + 1) return 0;
    memcpy(dst, k, n);
    dst[n] = 0;
    return n;
}

size_t csvPoint(char* dst, size_t cap, int32_t lat7, int32_t lon7, int16_t altM, uint32_t epoch) {
    char lat[20], lon[20], iso[24];
    fmtDeg(lat, sizeof lat, lat7);
    fmtDeg(lon, sizeof lon, lon7);
    if (epoch) epochToIso(epoch, iso, sizeof iso);
    else iso[0] = 0;
    const int wrote = snprintf(dst, cap, "%s,%s,%s,%d\n", iso, lat, lon, (int)altM);
    if (wrote < 0 || !dst || (size_t)wrote >= cap) return 0;
    return (size_t)wrote;
}

size_t meshLine(char* dst, size_t cap, uint32_t epoch, int16_t rssi,
                const char* sender, const char* text) {
    char iso[24];
    if (epoch) epochToIso(epoch, iso, sizeof iso);
    else snprintf(iso, sizeof iso, "-");
    char sbuf[48], tbuf[160];
    size_t sn = 0, tn = 0;
    if (sender) {
        for (; sender[sn] && sn + 1 < sizeof sbuf; sn++) sbuf[sn] = cleanChar(sender[sn]);
    }
    sbuf[sn] = 0;
    if (text) {
        for (; text[tn] && tn + 1 < sizeof tbuf; tn++) tbuf[tn] = cleanChar(text[tn]);
    }
    tbuf[tn] = 0;
    const int wrote = snprintf(dst, cap, "%s %d %s %s\n", iso, (int)rssi,
                               sn ? sbuf : "-", tn ? tbuf : "-");
    if (wrote < 0 || !dst || (size_t)wrote >= cap) return 0;
    return (size_t)wrote;
}

void epochToIso(uint32_t epoch, char* out, size_t n) {
    if (!out || n < 21) {
        if (out && n) out[0] = 0;
        return;
    }
    // Howard Hinnant's civil_from_days, public domain. Days are Unix days.
    const uint32_t sod = epoch % 86400u;
    const uint32_t hour = sod / 3600u;
    const uint32_t min = (sod % 3600u) / 60u;
    const uint32_t sec = sod % 60u;
    int32_t z = (int32_t)(epoch / 86400u) + 719468;
    const int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    const uint32_t doe = (uint32_t)(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    int32_t y = (int32_t)yoe + era * 400;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    const uint32_t mp = (5u * doy + 2u) / 153u;
    const uint32_t d = doy - (153u * mp + 2u) / 5u + 1u;
    const uint32_t m = mp < 10 ? mp + 3u : mp - 9u;
    y += (m <= 2);
    snprintf(out, n, "%04d-%02u-%02uT%02u:%02u:%02uZ",
             (int)y, (unsigned)m, (unsigned)d, (unsigned)hour, (unsigned)min, (unsigned)sec);
}

}  // namespace PodLog
