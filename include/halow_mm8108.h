// SquachWatch-CYD — Morse Micro MM8108 Wi-Fi HaLow (802.11ah), behind
// -DHALOW_MM8108=1.
//
// Channel plan, passive scan and beacon capture. The chip does not boot
// without Morse Micro's transceiver firmware and a board configuration file
// (BCF). Those blobs are not in this tree. See docs/GNSS_L1L5_AND_HALOW.md.
//
// Nothing here transmits. scanPoll() only advances a dwell across the 1 MHz
// channels of one region; the SDK is what retunes the radio.
#pragma once
#include "halow_transport.h"
#include <stdint.h>
#include <stddef.h>

// Unset pins mean "do not touch the bus". A board that wires an MM8108 sets
// the SPI pins (or HALOW_BUS_SDIO=1) on its environment. Region is 0 US,
// 1 EU, 2 UK, 3 AU, 4 JP.
#ifndef HALOW_SPI_SCK
#define HALOW_SPI_SCK -1
#endif
#ifndef HALOW_SPI_MISO
#define HALOW_SPI_MISO -1
#endif
#ifndef HALOW_SPI_MOSI
#define HALOW_SPI_MOSI -1
#endif
#ifndef HALOW_SPI_CS
#define HALOW_SPI_CS -1
#endif
#ifndef HALOW_SPI_IRQ
#define HALOW_SPI_IRQ -1
#endif
#ifndef HALOW_SPI_RST
#define HALOW_SPI_RST -1
#endif
#ifndef HALOW_SPI_BUSY
#define HALOW_SPI_BUSY -1
#endif
#ifndef HALOW_SPI_HZ
#define HALOW_SPI_HZ 10000000
#endif
#ifndef HALOW_BUS_SDIO
#define HALOW_BUS_SDIO 0
#endif
#ifndef HALOW_REGION
#define HALOW_REGION 0
#endif

namespace Halow {

enum class Region : uint8_t { US = 0, EU = 1, UK = 2, AU = 3, JP = 4 };

struct Channel {
    Region   region;
    uint16_t bwKhz;
    uint8_t  number;       // 1-based within that bandwidth
    uint32_t centerKhz;
};

struct Beacon {
    uint8_t  bssid[6];
    char     ssid[33];
    uint8_t  channel;      // from the DS IE, else the channel the scan was on
    int8_t   rssiDbm;
    uint16_t intervalTu;
    bool     present;
};

struct FrameView {
    const uint8_t* data;
    size_t         len;
    int8_t         rssiDbm;
    uint8_t        channel;  // used when the frame has no DS parameter set
    uint32_t       atMs;
};

constexpr int BEACON_SLOTS = 8;

using BeaconHook = void (*)(const Beacon& b, void* ctx);

struct Scan {
    Region   region = Region::US;
    uint8_t  index = 0;     // 0-based into the 1 MHz list
    uint8_t  total = 0;
    uint32_t dwellMs = 0;
    uint32_t changedAt = 0;
    bool     running = false;
    Beacon   heard[BEACON_SLOTS];
    uint8_t  heardN = 0;
    BeaconHook hook = nullptr;
    void*    hookCtx = nullptr;
};

struct BringUp {
    bool     busReady;
    bool     firmwareBundled;  // always false: the blob is not in this build
    Region   region;
    char     detail[96];
};

// False when the channel is outside that region's plan, or its edges would
// leave the band.
bool channel(Region region, uint16_t bwKhz, uint8_t number, Channel& out);
uint8_t channelCount(Region region, uint16_t bwKhz);
const char* regionName(Region region);

// 802.11 beacon (frame control 0x80). Addr3 is the BSSID. SSID element 0 and
// DS element 3 are read; a hidden SSID is still a beacon. A truncated IE
// rejects the frame.
bool parseBeacon(const FrameView& frame, Beacon& out);

void scanStart(Scan& s, Region region, uint32_t dwellMs, uint32_t nowMs);
const Channel* scanCurrent(const Scan& s, Channel& out);
// True when the dwell elapsed and the scan moved to the next 1 MHz channel.
bool scanPoll(Scan& s, uint32_t nowMs);
void scanSetHook(Scan& s, BeaconHook hook, void* ctx);
// True when `frame` was a beacon and was stored (or refreshed) in the ring.
bool scanNote(Scan& s, const FrameView& frame);

// Logs the region and that firmware is external. Starts SPI only when
// HALOW_SPI_SCK/MISO/MOSI/CS are all set; otherwise the panel's bus is left
// alone. SDIO (HALOW_BUS_SDIO=1) is named and not started.
BringUp bringUp();

// Stable sentence for logs and the host test.
const char* firmwareNote();

}  // namespace Halow
