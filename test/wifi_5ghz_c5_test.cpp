// 5 GHz channel catalog, the slice planner, and the companion frame codec.
// Host only: no ESP-IDF, no pin, no radio. The numbers pinned here are the
// ones docs/ESP32_C5_5GHZ_802154.md describes.
#include "wifi_5ghz_c5.h"
#include "test_util.h"
#include <cstring>

using namespace Wifi5C5;

static int g_txN = 0;
static uint8_t g_tx[128];
static int g_rxN = 0, g_rxR = 0;
static uint8_t g_rx[128];

static int pipeRead(uint8_t* dst, int cap, void*) {
    int n = 0;
    while (n < cap && g_rxR < g_rxN) dst[n++] = g_rx[g_rxR++];
    return n;
}
static int pipeWrite(const uint8_t* src, int n, void*) {
    if (g_txN + n > (int)sizeof g_tx) n = (int)sizeof g_tx - g_txN;
    if (n < 0) n = 0;
    memcpy(g_tx + g_txN, src, (size_t)n);
    g_txN += n;
    return n;
}

static void pushRx(const uint8_t* p, unsigned n) {
    memcpy(g_rx, p, n);
    g_rxN = (int)n;
    g_rxR = 0;
}

int main() {
    suite("catalog");
    ck("28 channels", catalog()[kCatalog - 1].channel == 177 && kCatalog == 28);
    bool freqOk = true, bitOk = true, dfsOk = true, uniq = true;
    uint8_t seen[256] = {0};
    for (uint8_t i = 0; i < kCatalog; i++) {
        const ChanInfo& c = catalog()[i];
        if (c.freqMhz != (uint16_t)(5000 + 5 * c.channel)) freqOk = false;
        if (c.idfBit != (uint8_t)(i + 1)) bitOk = false;
        if (seen[c.channel]) uniq = false;
        seen[c.channel] = 1;
        const bool dfs = c.unii == 2 || c.unii == 3;
        if ((bool)c.dfs != dfs) dfsOk = false;
        if (i && c.channel <= catalog()[i - 1].channel) uniq = false;
    }
    ck("center = 5000 + 5*channel", freqOk);
    ck("idf bits are 1..28 in order", bitOk);
    ck("dfs on UNII-2 and UNII-2e only", dfsOk);
    ck("channels unique and rising", uniq);
    ck("36 is UNII-1 5180 bit 1", find(36) && find(36)->unii == 1 && find(36)->freqMhz == 5180 && find(36)->idfBit == 1 && !find(36)->dfs);
    ck("52 is UNII-2 dfs", find(52) && find(52)->unii == 2 && find(52)->dfs);
    ck("100 is UNII-2e", find(100) && find(100)->unii == 3 && find(100)->idfBit == 9);
    ck("149 is UNII-3 bit 21", find(149) && find(149)->unii == 4 && find(149)->freqMhz == 5745 && find(149)->idfBit == 21 && !find(149)->twentyOnly);
    ck("165 is 20 MHz only", find(165) && find(165)->twentyOnly && find(165)->freqMhz == 5825);
    ck("177 is the last FCC channel", find(177) && find(177)->idfBit == 28 && find(177)->freqMhz == 5885);
    ck("14 and 38 are not 5 GHz channels", !find(14) && !find(38) && !find(0));
    ck("bit 21 is channel 149", channelForBit(21) == 149);
    ck("bit 0 and 29 are nothing", channelForBit(0) == 0 && channelForBit(29) == 0);

    suite("regulatory sets");
    ck("world 19", allowedCount(Domain::World) == 19);
    ck("etsi 19", allowedCount(Domain::Etsi) == 19);
    ck("etsi-srd 24", allowedCount(Domain::EtsiSrd) == 24);
    ck("japan 20", allowedCount(Domain::Japan) == 20);
    ck("fcc 28", allowedCount(Domain::Fcc) == 28);
    ck("36 allowed everywhere",
       channelAllowed(Domain::World, 36) && channelAllowed(Domain::Fcc, 36) &&
       channelAllowed(Domain::Etsi, 36) && channelAllowed(Domain::Japan, 36));
    ck("140 in world, 144 is not", channelAllowed(Domain::World, 140) && !channelAllowed(Domain::World, 144) && !channelAllowed(Domain::Etsi, 144));
    ck("144 in japan and fcc", channelAllowed(Domain::Japan, 144) && channelAllowed(Domain::Fcc, 144));
    ck("149 in fcc and etsi-srd only",
       channelAllowed(Domain::Fcc, 149) && channelAllowed(Domain::EtsiSrd, 149) &&
       !channelAllowed(Domain::World, 149) && !channelAllowed(Domain::Etsi, 149) && !channelAllowed(Domain::Japan, 149));
    ck("169 is fcc only", channelAllowed(Domain::Fcc, 169) && !channelAllowed(Domain::EtsiSrd, 169) && !channelAllowed(Domain::Japan, 169));
    ck("names", strcmp(domainName(Domain::World), "world") == 0 && strcmp(uniiName(3), "UNII-2e") == 0);
    uint8_t list[28];
    ck("fill world is 19 and starts at 36", fillAllowed(Domain::World, list, 28) == 19 && list[0] == 36 && list[18] == 140);

    suite("slice planner");
    HopPlan plan;
    ck("world default", plan.domain() == Domain::World);
    ck("two quiet channels first", plan.buildSlice() == 2 && plan.sliceAt(0) == 36 && plan.sliceAt(1) == 40);
    uint16_t sum = 0;
    for (uint8_t i = 0; i < plan.sliceLen(); i++) sum = (uint16_t)(sum + plan.dwellAt(i));
    ck("quiet dwell 150 each", plan.dwellAt(0) == kQuietMs && sum == 300 && sum <= kSliceMs);
    ck("rotation continues at 44", plan.buildSlice() == 2 && plan.sliceAt(0) == 44 && plan.sliceAt(1) == 48);
    ck("current then advance", plan.current() == 44 && plan.advance() && plan.current() == 48 && !plan.advance());

    plan.noteVisit(36, 10, 250, kBusyMs);
    ck("10 frames in 250 ms is 10/s x16", plan.rate16(36) == 160);
    plan.noteVisit(36, 10, 250, kBusyMs);
    ck("second visit smooths to 280", plan.rate16(36) == 280);
    plan.noteVisit(36, 0, 701, kBusyMs);
    ck("a visit past 2*dwell+200 is ignored", plan.rate16(36) == 280);
    HopPlan decay;
    // 1 frame in 800 ms is 20/s x16, and /4 of smoothing lands on 5. The
    // dwell passed in has to make 800 ms a fair visit (limit is 2*dwell+200).
    decay.noteVisit(52, 1, 800, 400);
    ck("rate 5 sticks", decay.rate16(52) == 5);
    decay.noteVisit(52, 0, 250, kBusyMs);
    ck("smoothed below 4 becomes silent", decay.rate16(52) == 0);

    HopPlan busy;
    busy.setDomain(Domain::Fcc);
    for (uint8_t b = 1; b <= 7; b++) busy.noteVisit(channelForBit(b), 4, 250, kBusyMs);
    ck("six busy fill the 1.5 s budget", busy.buildSlice() == 6);
    sum = 0;
    bool allBusy = true, inOrder = true;
    for (uint8_t i = 0; i < busy.sliceLen(); i++) {
        sum = (uint16_t)(sum + busy.dwellAt(i));
        if (busy.dwellAt(i) != kBusyMs) allBusy = false;
        if (busy.sliceAt(i) != channelForBit((uint8_t)(i + 1))) inOrder = false;
    }
    ck("budget is exactly 1500 and in bit order", sum == 1500 && allBusy && inOrder);
    ck("channel 64 did not fit", busy.sliceAt(0) == 36 && busy.sliceLen() == 6);

    HopPlan masked;
    masked.setRadioBit(1, false);
    ck("a refused channel is skipped", masked.buildSlice() == 2 && masked.sliceAt(0) == 40 && masked.sliceAt(1) == 44);
    HopPlan none;
    for (uint8_t b = 1; b <= 28; b++) none.setRadioBit(b, false);
    ck("nothing allowed means an empty slice", none.buildSlice() == 0 && none.current() == 0);

    HopPlan worldBusy;
    worldBusy.noteVisit(149, 8, 250, kBusyMs); // not in the world set
    worldBusy.noteVisit(36, 8, 250, kBusyMs);
    ck("149 is remembered but not scheduled under world",
       worldBusy.rate16(149) == 128 && worldBusy.buildSlice() >= 1 && worldBusy.sliceAt(0) == 36);
    bool leaked = false;
    for (uint8_t i = 0; i < worldBusy.sliceLen(); i++) if (!channelAllowed(Domain::World, worldBusy.sliceAt(i))) leaked = true;
    ck("every scheduled channel is in the domain", !leaked);

    suite("companion codec");
    uint8_t wire[32];
    unsigned n = FrameCodec::encode((uint8_t)Cmd::Hello, 0, 0, wire, sizeof wire);
    ck("hello is 7 bytes", n == 7 && wire[0] == 0xA5 && wire[1] == 0x5A && wire[2] == 1 && wire[3] == (uint8_t)Cmd::Hello && wire[4] == 0);
    ck("crc of an empty hello is 0xC89D", wire[5] == 0x9D && wire[6] == 0xC8);
    ck("crc helper agrees", FrameCodec::crc16(wire + 2, 3) == 0xC89D);
    FrameCodec codec;
    Msg msg;
    bool got = false;
    for (unsigned i = 0; i < n; i++) if (codec.feed(wire[i], msg)) got = true;
    ck("feed reassembles hello", got && msg.cmd == (uint8_t)Cmd::Hello && msg.len == 0);
    wire[5] ^= 0xFF;
    codec.reset();
    got = false;
    for (unsigned i = 0; i < n; i++) if (codec.feed(wire[i], msg)) got = true;
    ck("a bad crc is not a frame", !got);
    uint8_t pay[1] = { 36 };
    n = FrameCodec::encode((uint8_t)Cmd::SetChannel, pay, 1, wire, sizeof wire);
    uint8_t stream[64];
    stream[0] = 0x00; stream[1] = 0xA5; // noise, then a false start
    memcpy(stream + 2, wire, n);
    memcpy(stream + 2 + n, wire, n);
    codec.reset();
    int frames = 0;
    uint8_t last = 0;
    for (unsigned i = 0; i < 2 + n + n; i++) if (codec.feed(stream[i], msg)) { frames++; last = msg.payload[0]; }
    ck("noise then two set-channel frames", frames == 2 && last == 36 && msg.len == 1);
    ck("encode rejects a short buffer", FrameCodec::encode((uint8_t)Cmd::Hello, 0, 0, wire, 6) == 0);

    suite("pipe and commands");
    g_txN = 0; g_rxN = 0; g_rxR = 0;
    BytePipe pipe = { pipeRead, pipeWrite, 0 };
    attachPipe(&pipe);
    ck("role on the host is tables", strcmp(roleName(), "tables") == 0);
    ck("begin is idempotent", begin() && begin());
    TransportPins bad = {};
    bad.tx = bad.rx = -1;
    ck("uart without pins is refused", !startTransport(Transport::Uart, bad));
    TransportPins sdio = {};
    sdio.sdioClk = 10; sdio.sdioCmd = 11; sdio.sdioD0 = 12; sdio.sdioD1 = 13; sdio.sdioD2 = 14; sdio.sdioD3 = 15; sdio.sdioRst = 9;
    ck("sdio pins are accepted, the wire is the pipe", startTransport(Transport::Sdio, sdio) && transport() == Transport::Sdio && transportReady());
    n = FrameCodec::encode((uint8_t)Cmd::SetChannel, pay, 1, wire, sizeof wire);
    pushRx(wire, n);
    poll(0);
    ck("set-channel 36 tunes and acks", tunedChannel() == 36 && g_txN >= 7);
    codec.reset();
    got = false;
    for (int i = 0; i < g_txN; i++) if (codec.feed(g_tx[i], msg)) got = true;
    ck("ack echoes set-channel and status 0", got && msg.cmd == (uint8_t)Cmd::Ack && msg.len == 2 && msg.payload[0] == (uint8_t)Cmd::SetChannel && msg.payload[1] == 0);
    uint8_t badCh[1] = { 38 };
    n = FrameCodec::encode((uint8_t)Cmd::SetChannel, badCh, 1, wire, sizeof wire);
    pushRx(wire, n);
    g_txN = 0;
    poll(0);
    ck("channel 38 is rejected and the tune stays 36", tunedChannel() == 36);
    codec.reset();
    got = false;
    for (int i = 0; i < g_txN; i++) if (codec.feed(g_tx[i], msg)) got = true;
    ck("the nack status is 0xFF", got && msg.payload[1] == 0xFF);
    uint8_t dom[1] = { (uint8_t)Domain::Fcc };
    n = FrameCodec::encode((uint8_t)Cmd::Hop, dom, 1, wire, sizeof wire);
    pushRx(wire, n);
    poll(0);
    ck("hop selects the fcc set", domain() == Domain::Fcc);
    uint8_t on[1] = { 1 };
    n = FrameCodec::encode((uint8_t)Cmd::Sniff, on, 1, wire, sizeof wire);
    pushRx(wire, n);
    poll(0);
    ck("sniff on", sniffing());
    ck("no local probe without a 5 GHz radio", probeLocal(list, 28, true) == 0);
    attachPipe(0);
    ck("detaching the pipe drops readiness", !transportReady());

    return report();
}
