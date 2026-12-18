// MSPM0L1306 gauge frames, the shared CRC, the TMAG5273 angle, and the
// CrossLink-NX timing check. No pins: the bytes a UART would carry.
#include "supervisor_mspm0.h"
#include "sig27_crc.h"
#include "tmag5273_knob.h"
#include "signature27_dsi.h"
#include "test_util.h"
#include <cstring>
#include <cstdint>

static MspM0::Gauge sample() {
    MspM0::Gauge g;
    g.soc = 81;
    g.mv = 4120;
    g.ma = 37;
    g.decidegC = 250;
    g.gaugeStatus = 0x00C0;
    g.flags = (uint8_t)(MspM0::F_CHARGING | MspM0::F_PRESENT | MspM0::F_SOC_VALID);
    g.fault = 0;
    return g;
}

int main() {
    suite("CRC-16/CCITT-FALSE");
    const char* digits = "123456789";
    ck("check value 0x29B1", sig27Crc16((const uint8_t*)digits, 9) == 0x29B1);
    ck("empty buffer is the init value", sig27Crc16(nullptr, 0) == 0xFFFF);

    suite("Gauge frame");
    const MspM0::Gauge g = sample();
    uint8_t frame[MspM0::FRAME_MAX];
    const size_t n = MspM0::encodeGauge(frame, sizeof frame, 7, g);
    ck("encoded", n == 7 + MspM0::GAUGE_LEN);
    ck("sof and version", frame[0] == 0xA5 && frame[1] == 0x01);
    ck("length and type", frame[2] == MspM0::GAUGE_LEN && frame[3] == MspM0::TYPE_GAUGE);
    ck("sequence", frame[4] == 7);

    uint8_t type = 0, seq = 0;
    MspM0::Gauge out;
    ck("decodes", MspM0::decode(frame, n, &type, &seq, &out));
    ck("type and seq", type == MspM0::TYPE_GAUGE && seq == 7);
    ck("percent", out.soc == 81);
    ck("millivolts", out.mv == 4120);
    ck("charge current is positive", out.ma == 37);
    ck("25.0 C", out.decidegC == 250);
    ck("status word", out.gaugeStatus == 0x00C0);
    ck("flags", out.flags == g.flags && out.fault == 0);

    frame[6] = (uint8_t)(frame[6] ^ 0x01);
    ck("a flipped payload bit is refused", !MspM0::decode(frame, n, &type, &seq, &out));
    frame[6] = (uint8_t)(frame[6] ^ 0x01);
    ck("restored frame decodes again", MspM0::decode(frame, n, nullptr, nullptr, nullptr));
    ck("truncated frame is refused", !MspM0::decode(frame, n - 1, nullptr, nullptr, nullptr));
    ck("short buffer is refused", !MspM0::decode(frame, 4, nullptr, nullptr, nullptr));

    uint8_t neg[MspM0::FRAME_MAX];
    MspM0::Gauge d = g;
    d.ma = -840;
    d.flags = (uint8_t)(MspM0::F_DISCHARGE | MspM0::F_PRESENT | MspM0::F_SOC_VALID);
    MspM0::encodeGauge(neg, sizeof neg, 1, d);
    MspM0::decode(neg, 7 + MspM0::GAUGE_LEN, nullptr, nullptr, &out);
    ck("discharge current stays negative", out.ma == -840);
    ck("discharge flag", (out.flags & MspM0::F_DISCHARGE) != 0);

    suite("Byte at a time");
    MspM0::Parser p;
    bool got = false;
    for (size_t i = 0; i < n; i++) got = p.feed(frame[i]);
    ck("the last byte completes it", got);
    ck("parser length", p.frameLen() == n);
    ck("parser bytes match", memcmp(p.frame(), frame, n) == 0);
    // Noise, then a second frame.
    p.feed(0x00);
    p.feed(0x11);
    uint8_t req[16];
    const size_t rn = MspM0::encodeReq(req, sizeof req, 3);
    bool reqGot = false;
    for (size_t i = 0; i < rn; i++) reqGot = p.feed(req[i]);
    ck("a poll frame after noise", reqGot);
    uint8_t rt = 0, rs = 0;
    ck("poll decodes", MspM0::decode(p.frame(), p.frameLen(), &rt, &rs, nullptr));
    ck("poll type and seq", rt == MspM0::TYPE_REQ && rs == 3 && p.frameLen() == 7);

    suite("Battery line");
    char line[32];
    MspM0::formatLine(line, sizeof line, &g, true);
    ck("settings cell", strcmp(line, "81% 4.12V +37mA") == 0);
    MspM0::formatLine(line, sizeof line, &g, false);
    ck("stale sample is no gauge", strcmp(line, "NO GAUGE") == 0);
    d.flags = (uint8_t)(MspM0::F_FAULT | MspM0::F_PRESENT | MspM0::F_SOC_VALID);
    d.soc = 12;
    MspM0::formatLine(line, sizeof line, &d, true);
    ck("fault wins the row", strcmp(line, "FAULT 12%") == 0);
    ck("line fits the 23-character cell", strlen(line) <= 23);

    suite("TMAG5273 angle");
    ck("zero", Tmag5273::wholeDegrees(0) == 0);
    ck("90 degrees is the high 12 bits", Tmag5273::wholeDegrees((uint16_t)(90u << 4)) == 90);
    ck("fractional nibble does not bump the degree", Tmag5273::wholeDegrees((uint16_t)((180u << 4) | 15u)) == 180);
    ck("past 360 clamps", Tmag5273::wholeDegrees(0xFFFF) == 359);
    ck("short turn across the wrap", Tmag5273::deltaDegrees(350, 10) == 20);
    ck("the other way", Tmag5273::deltaDegrees(10, 350) == -20);
    ck("half turn stays positive", Tmag5273::deltaDegrees(0, 180) == 180);
    int16_t left = 0;
    ck("30-degree detents", Tmag5273::stepsFromDelta(75, 30, &left) == 2 && left == 15);
    ck("a short of a detent waits", Tmag5273::stepsFromDelta(15, 30, &left) == 0 && left == 15);

    suite("CrossLink-NX timing");
    const Sig27Dsi::Timing t = Sig27Dsi::defaults();
    const char* why = "unset";
    ck("default mode is consistent", Sig27Dsi::valid(t, &why));
    ck("no reason on a good mode", why == nullptr);
    // 720+20+40+40 = 820, 1280+4+12+20 = 1316, times 60.
    ck("pixel clock", Sig27Dsi::pixelClockHz(t) == 820u * 1316u * 60u);
    ck("active area matches the blit framebuffer", t.hRes == 720 && t.vRes == 1280);
    ck("two lanes", t.lanes == 2);
    Sig27Dsi::Timing bad = t;
    bad.lanes = 0;
    ck("no lanes is refused", !Sig27Dsi::valid(bad, &why) && why != nullptr);
    bad = t;
    bad.laneMbps = 1;
    ck("a lane rate under the bit rate is refused", !Sig27Dsi::valid(bad, &why));
    char desc[180];
    ck("describe fits a log line", Sig27Dsi::describe(desc, sizeof desc, t) > 0 && strstr(desc, "timing ok") != nullptr);

    return report();
}
