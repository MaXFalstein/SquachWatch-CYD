#include "signature27_dsi.h"
#include <stdio.h>

namespace Sig27Dsi {

uint32_t pixelClockHz(const Timing& t) {
    const uint32_t ht = (uint32_t)t.hRes + t.hSync + t.hBack + t.hFront;
    const uint32_t vt = (uint32_t)t.vRes + t.vSync + t.vBack + t.vFront;
    return ht * vt * (uint32_t)t.fps;
}

uint32_t laneMbpsMin(const Timing& t) {
    if (!t.lanes) return 0xFFFFFFFFu;
    const uint64_t bits = (uint64_t)pixelClockHz(t) * 16ull;
    const uint64_t den = (uint64_t)t.lanes * 1000000ull;
    return (uint32_t)((bits + den - 1ull) / den);
}

bool valid(const Timing& t, const char** why) {
    const char* w = nullptr;
    if (t.lanes < 1 || t.lanes > 4) w = "lanes must be 1..4";
    else if (!t.hRes || !t.vRes)    w = "active area is empty";
    else if (!t.fps)                w = "fps is 0";
    else if (!t.hSync || !t.vSync)  w = "sync width is 0";
    else if (t.laneMbps < laneMbpsMin(t)) w = "lane rate is under the RGB565 bit rate";
    if (why) *why = w;
    return w == nullptr;
}

int describe(char* out, size_t n, const Timing& t) {
    const char* why = nullptr;
    const bool ok = valid(t, &why);
    return snprintf(out, n,
                    "DSI %ux%u @ %u fps, %u lanes, %u Mbps (need %u), pclk %lu Hz, LDO %u mV, %s%s%s",
                    (unsigned)t.hRes, (unsigned)t.vRes, (unsigned)t.fps,
                    (unsigned)t.lanes, (unsigned)t.laneMbps, (unsigned)laneMbpsMin(t),
                    (unsigned long)pixelClockHz(t), (unsigned)t.ldoMv,
                    ok ? "timing ok" : "timing BAD",
                    why ? ": " : "",
                    why ? why : "");
}

}  // namespace Sig27Dsi
