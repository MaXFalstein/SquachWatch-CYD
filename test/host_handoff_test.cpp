// Sailfish handoff frames, and the capture bytes those frames carry.
#include "host_handoff.h"
#include "pod_log.h"
#include "sig27_crc.h"
#include "test_util.h"
#include <cstring>
#include <cstdint>
#include <cstdio>

static bool hasBytes(const uint8_t* p, uint16_t n, const char* s) {
    const size_t L = strlen(s);
    if (!p || L > n) return false;
    for (uint16_t i = 0; i + L <= n; i++) if (memcmp(p + i, s, L) == 0) return true;
    return false;
}

static uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool respond(Handoff::MemCatalog& mem, const uint8_t* req, size_t n,
                    uint8_t* resp, size_t cap, size_t* rn, uint16_t chunk) {
    Handoff::Catalog cat;
    mem.bind(cat);
    return Handoff::handle(req, n, resp, cap, rn, cat, chunk);
}

int main() {
    suite("Names");
    ck("plain file", Handoff::nameOk("wifi.pcap"));
    ck("slash is a path, not a name", !Handoff::nameOk("sig27/wifi.pcap"));
    ck("empty", !Handoff::nameOk(""));
    ck("dotdot", !Handoff::nameOk(".."));

    suite("Capture bytes");
    uint8_t hdr[24];
    ck("pcap header is 24 bytes", PodLog::pcapFileHeader(hdr, sizeof hdr, PodLog::LINK_IEEE802_11) == 24);
    ck("pcap magic", rd32(hdr) == 0xA1B2C3D4u);
    ck("link type 105", rd32(hdr + 20) == 105);
    const uint8_t frame[] = { 0x80, 0x00, 0x00, 0x00 };
    uint8_t rec[64];
    const size_t rn = PodLog::pcapPacket(rec, sizeof rec, 1000, 5, frame, sizeof frame, 24);
    ck("packet record", rn == 20 && rd32(rec) == 1000 && rd32(rec + 8) == 4 && rd32(rec + 12) == 24);
    ck("frame bytes follow the record header", memcmp(rec + 16, frame, 4) == 0);

    uint8_t ble[32];
    const uint8_t adv[] = { 0x02, 0x01, 0x06 };
    const size_t bn = PodLog::btlePhdr(ble, sizeof ble, 37, -62, adv, sizeof adv);
    ck("LE PHDR is 10 plus the payload", bn == 13);
    ck("channel and rssi", ble[0] == 37 && (int8_t)ble[1] == -62);
    ck("advertising access address", rd32(ble + 4) == 0x8E89BED6u);

    char gpx[200];
    const size_t gp = PodLog::gpxPoint(gpx, sizeof gpx, 481173000, 115166666, 545, 1609459200u);
    ck("gpx point written", gp > 0);
    ck("latitude", strstr(gpx, "lat=\"48.1173000\"") != nullptr);
    ck("longitude", strstr(gpx, "lon=\"11.5166666\"") != nullptr);
    ck("known epoch", strstr(gpx, "2021-01-01T00:00:00Z") != nullptr);
    char iso[24];
    PodLog::epochToIso(0, iso, sizeof iso);
    ck("unix epoch", strcmp(iso, "1970-01-01T00:00:00Z") == 0);

    char csv[120];
    PodLog::csvHeader(csv, sizeof csv);
    ck("csv header", strcmp(csv, "time,lat,lon,alt_m\n") == 0);
    char mesh[160];
    const size_t mn = PodLog::meshLine(mesh, sizeof mesh, 1609459200u, -90, "ada", "hello\nthere");
    ck("mesh line", mn > 0 && strstr(mesh, "2021-01-01T00:00:00Z -90 ada hello there\n") != nullptr);

    suite("List, fetch, delete, stream");
    Handoff::MemCatalog mem;
    uint8_t pcap[64];
    size_t pn = PodLog::pcapFileHeader(pcap, sizeof pcap, PodLog::LINK_IEEE802_11);
    pn += PodLog::pcapPacket(pcap + pn, sizeof pcap - pn, 50, 0, frame, sizeof frame, sizeof frame);
    ck("stored wifi capture", mem.append("wifi.pcap", PodLog::WIFI_PCAP, pcap, pn, 50));
    const char* track = "<gpx>one</gpx>\n";
    ck("stored track", mem.append("track.gpx", PodLog::GNSS_GPX, (const uint8_t*)track, strlen(track), 60));
    const char* logln = "hello\n";
    ck("stored mesh log", mem.append("mesh.log", PodLog::MESH_LOG, (const uint8_t*)logln, strlen(logln), 70));

    uint8_t req[64], resp[Handoff::FRAME_MAX];
    size_t reqN = Handoff::encode(req, sizeof req, Handoff::OP_LIST, 0, 9, nullptr, 0);
    size_t respN = 0;
    ck("list handled", respond(mem, req, reqN, resp, sizeof resp, &respN, 240));
    uint8_t op = 0, flags = 0;
    uint16_t seq = 0, len = 0;
    const uint8_t* pay = nullptr;
    ck("list frame", Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len));
    ck("list is a response", op == Handoff::OP_LIST && (flags & Handoff::FL_RESP) && seq == 9);
    ck("three names are in the body", pay && hasBytes(pay, len, "wifi.pcap") &&
       hasBytes(pay, len, "track.gpx") && hasBytes(pay, len, "mesh.log"));

    // A chunk too small for three records sets the more flag.
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 40);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("short chunk asks for another list", (flags & Handoff::FL_MORE) != 0);

    uint8_t namePay[16];
    namePay[0] = 9;
    memcpy(namePay + 1, "wifi.pcap", 9);
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_FETCH, 0, 4, namePay, 10);
    respN = 0;
    ck("fetch handled", respond(mem, req, reqN, resp, sizeof resp, &respN, 240));
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("fetch response", op == Handoff::OP_FETCH && (flags & Handoff::FL_RESP) && !(flags & Handoff::FL_ERR));
    ck("fetch kind and size", pay && pay[0] == PodLog::WIFI_PCAP && rd32(pay + 1) == (uint32_t)pn);
    const uint16_t gotN = rd16(pay + 9);
    ck("fetch body is the pcap", gotN == pn && memcmp(pay + 11, pcap, pn) == 0);
    ck("small file is not a stream", (flags & Handoff::FL_MORE) == 0);

    // Force the more-flag by a tiny chunk, then stream the bytes.
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 20);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("big file relative to the chunk is a stream", (flags & Handoff::FL_MORE) != 0 && rd16(pay + 9) == 0);

    uint8_t spay[32];
    spay[0] = 9;
    memcpy(spay + 1, "wifi.pcap", 9);
    spay[10] = 0; spay[11] = 0; spay[12] = 0; spay[13] = 0;   // offset 0
    spay[14] = 8; spay[15] = 0;                               // max 8
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_STREAM, 0, 5, spay, 16);
    respN = 0;
    ck("stream handled", respond(mem, req, reqN, resp, sizeof resp, &respN, 240));
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("first chunk", op == Handoff::OP_STREAM && rd32(pay) == 0 && rd16(pay + 4) == 8);
    ck("chunk bytes", memcmp(pay + 6, pcap, 8) == 0);
    ck("more remains", (flags & Handoff::FL_MORE) != 0);

    // Past the end.
    spay[10] = 0xFF; spay[11] = 0xFF; spay[12] = 0; spay[13] = 0;
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_STREAM, 0, 6, spay, 16);
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 240);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("offset past the end is an error", (flags & Handoff::FL_ERR) && pay && pay[0] == Handoff::ERR_RANGE);

    namePay[0] = 8;
    memcpy(namePay + 1, "../x.pcap", 8);
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_DELETE, 0, 1, namePay, 9);
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 240);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("a bad name is refused", (flags & Handoff::FL_ERR) && pay && pay[0] == Handoff::ERR_NAME);

    namePay[0] = 9;
    memcpy(namePay + 1, "nope.pcap", 9);
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_DELETE, 0, 2, namePay, 10);
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 240);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("missing file", (flags & Handoff::FL_ERR) && pay && pay[0] == Handoff::ERR_FILE);

    memcpy(namePay + 1, "wifi.pcap", 9);
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_DELETE, 0, 3, namePay, 10);
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 240);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("delete acks", (flags & Handoff::FL_RESP) && !(flags & Handoff::FL_ERR) && len == 0);
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_FETCH, 0, 4, namePay, 10);
    respN = 0;
    respond(mem, req, reqN, resp, sizeof resp, &respN, 240);
    Handoff::decode(resp, respN, &op, &flags, &seq, &pay, &len);
    ck("fetch after delete", (flags & Handoff::FL_ERR) && pay && pay[0] == Handoff::ERR_FILE);

    suite("A bad CRC gets no answer");
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_LIST, 0, 1, nullptr, 0);
    req[9] ^= 0xFF;   // flip the CRC
    respN = 99;
    ck("handle declines", !respond(mem, req, reqN, resp, sizeof resp, &respN, 240));
    ck("no response bytes", respN == 0);

    suite("Parser");
    reqN = Handoff::encode(req, sizeof req, Handoff::OP_LIST, 0, 11, nullptr, 0);
    Handoff::Parser hp;
    hp.feed(0x00);
    bool done = false;
    for (size_t i = 0; i < reqN; i++) done = hp.feed(req[i]);
    ck("byte parser", done && hp.frameLen() == reqN);
    ck("crc covers the header", sig27Crc16(req, reqN - 2) == rd16(req + reqN - 2));

    return report();
}
