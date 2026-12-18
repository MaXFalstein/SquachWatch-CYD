#include "supervisor_mspm0.h"
#include "sig27_crc.h"
#include <string.h>
#include <stdio.h>

namespace MspM0 {
namespace {

void put16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}
uint16_t get16(const uint8_t* p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
int16_t getS16(const uint8_t* p) { return (int16_t)get16(p); }

bool crcOk(const uint8_t* frame, size_t n) {
    if (n < 7) return false;
    const uint16_t got = get16(frame + n - 2);
    const uint16_t want = sig27Crc16(frame + 1, n - 3);
    return got == want;
}

}  // namespace

size_t encode(uint8_t* dst, size_t cap, uint8_t type, uint8_t seq,
              const uint8_t* payload, uint8_t len) {
    if (!dst || len > PAY_MAX || cap < (size_t)len + 7) return 0;
    if (len && !payload) return 0;
    dst[0] = SOF;
    dst[1] = VER;
    dst[2] = len;
    dst[3] = type;
    dst[4] = seq;
    if (len) memcpy(dst + 5, payload, len);
    const uint16_t c = sig27Crc16(dst + 1, (size_t)4 + len);
    put16(dst + 5 + len, c);
    return (size_t)len + 7;
}

size_t encodeGauge(uint8_t* dst, size_t cap, uint8_t seq, const Gauge& g) {
    uint8_t p[GAUGE_LEN];
    p[0] = g.soc;
    put16(p + 1, g.mv);
    put16(p + 3, (uint16_t)g.ma);
    put16(p + 5, (uint16_t)g.decidegC);
    put16(p + 7, g.gaugeStatus);
    p[9] = g.flags;
    p[10] = g.fault;
    return encode(dst, cap, TYPE_GAUGE, seq, p, GAUGE_LEN);
}

size_t encodeReq(uint8_t* dst, size_t cap, uint8_t seq) {
    return encode(dst, cap, TYPE_REQ, seq, nullptr, 0);
}

bool decode(const uint8_t* frame, size_t n, uint8_t* type, uint8_t* seq, Gauge* g) {
    if (!frame || n < 7 || n > FRAME_MAX) return false;
    if (frame[0] != SOF || frame[1] != VER) return false;
    const uint8_t len = frame[2];
    if (len > PAY_MAX || n != (size_t)len + 7) return false;
    if (!crcOk(frame, n)) return false;
    if (type) *type = frame[3];
    if (seq) *seq = frame[4];
    if (g) {
        memset(g, 0, sizeof *g);
        if (frame[3] == TYPE_GAUGE && len == GAUGE_LEN) {
            const uint8_t* p = frame + 5;
            g->soc = p[0];
            g->mv = get16(p + 1);
            g->ma = getS16(p + 3);
            g->decidegC = getS16(p + 5);
            g->gaugeStatus = get16(p + 7);
            g->flags = p[9];
            g->fault = p[10];
        }
    }
    return true;
}

bool Parser::feed(uint8_t b) {
    // The previous call returned a finished frame. This byte starts the next one.
    if (_len && _have >= _len) reset();
    if (_have == 0) {
        if (b != SOF) return false;
        _buf[0] = b;
        _have = 1;
        _len = 0;
        return false;
    }
    if (_have >= FRAME_MAX) { reset(); return feed(b); }
    _buf[_have++] = b;
    if (_have == 3) {
        const uint8_t len = _buf[2];
        if (_buf[1] != VER || len > PAY_MAX) {
            // The byte after a false SOF might itself be a SOF.
            const uint8_t keep = _buf[_have - 1];
            reset();
            if (keep == SOF) return feed(keep);
            return false;
        }
        _len = (uint8_t)(len + 7);
    }
    if (!_len || _have < _len) return false;
    const bool ok = crcOk(_buf, _len);
    if (!ok) {
        reset();
        return false;
    }
    return true;
}

int formatLine(char* out, size_t n, const Gauge* g, bool fresh) {
    if (!out || !n) return 0;
    if (!fresh || !g || !(g->flags & F_PRESENT)) return snprintf(out, n, "NO GAUGE");
    if (g->flags & F_FAULT) {
        const unsigned pct = (g->flags & F_SOC_VALID) && g->soc <= 100 ? g->soc : 0;
        return snprintf(out, n, "FAULT %u%%", pct);
    }
    const unsigned pct = (g->flags & F_SOC_VALID) && g->soc <= 100 ? g->soc : 0;
    const unsigned v = g->mv;
    return snprintf(out, n, "%u%% %u.%02uV %+dmA", pct,
                    v / 1000u, (v % 1000u) / 10u, (int)g->ma);
}

}  // namespace MspM0
