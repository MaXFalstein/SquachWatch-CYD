// SquachWatch-CYD — MM8108 SPI/SDIO host transport. See halow_transport.h.
#include "halow_transport.h"
#if defined(HALOW_MM8108)
#include <string.h>
#if defined(ARDUINO)
#include <Arduino.h>
#include <SPI.h>
#endif

namespace HalowBus {

namespace {

SdioOps   s_sdio;
uint32_t  s_sdioAddr = 0;
bool      s_sdioOn = false;

bool sdioRead8(void* ctx, uint32_t addr, uint8_t* out) {
    if (!s_sdioOn || !s_sdio.cmd52 || !out) return false;
    return s_sdio.cmd52(ctx ? ctx : s_sdio.ctx, false, addr, out);
}
bool sdioWrite8(void* ctx, uint32_t addr, uint8_t value) {
    if (!s_sdioOn || !s_sdio.cmd52) return false;
    return s_sdio.cmd52(ctx ? ctx : s_sdio.ctx, true, addr, &value);
}
bool sdioTransfer(void* ctx, const Xfer& x) {
    if (!s_sdioOn || !s_sdio.cmd53 || !x.len) return false;
    void* c = ctx ? ctx : s_sdio.ctx;
    if (x.tx) return s_sdio.cmd53(c, true, s_sdioAddr, const_cast<uint8_t*>(x.tx), x.len, true);
    if (x.rx) return s_sdio.cmd53(c, false, s_sdioAddr, x.rx, x.len, true);
    return false;
}
bool sdioClaim(void*) { return s_sdioOn; }
void sdioRelease(void*) {}

#if defined(ARDUINO)
SpiPins s_spi;
bool    s_spiOn = false;

bool spiClaim(void*) {
    if (!s_spiOn) return false;
    SPI.beginTransaction(SPISettings(s_spi.hz ? s_spi.hz : 10000000, MSBFIRST, SPI_MODE0));
    if (s_spi.cs >= 0) digitalWrite(s_spi.cs, LOW);
    return true;
}
void spiRelease(void*) {
    if (s_spi.cs >= 0) digitalWrite(s_spi.cs, HIGH);
    SPI.endTransaction();
}
bool spiTransfer(void*, const Xfer& x) {
    if (!s_spiOn || !x.len) return false;
    for (size_t i = 0; i < x.len; i++) {
        const uint8_t tx = x.tx ? x.tx[i] : 0;
        const uint8_t rx = SPI.transfer(tx);
        if (x.rx) x.rx[i] = rx;
    }
    return true;
}
void spiReset(void*, bool asserted) {
    if (s_spi.reset < 0) return;
    digitalWrite(s_spi.reset, asserted ? LOW : HIGH);
}
bool spiBusy(void*) {
    if (s_spi.busy < 0) return false;
    return digitalRead(s_spi.busy) == HIGH;
}
// Register reads are the SDK's framing on top of transfer(), not a bare byte.
bool spiRead8(void*, uint32_t, uint8_t*) { return false; }
bool spiWrite8(void*, uint32_t, uint8_t) { return false; }
#endif

}  // namespace

Identify readChipId(const BusOps& bus, uint32_t reg) {
    Identify r;
    if (!bus.read8) return r;
    if (bus.claim && !bus.claim(bus.ctx)) return r;
    uint8_t b[4];
    bool ok = true;
    for (int i = 0; i < 4 && ok; i++) ok = bus.read8(bus.ctx, reg + (uint32_t)i, &b[i]);
    if (bus.release) bus.release(bus.ctx);
    if (!ok) return r;
    const uint32_t w = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
                       ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    r.ok = true;
    r.chipId = (uint16_t)(w & 0xffff);
    r.isMm8108 = r.chipId == MM8108B2_CHIP_ID;
    return r;
}

bool exchange(const BusOps& bus, const uint8_t* tx, uint8_t* rx, size_t n) {
    if (!n || !bus.transfer) return false;
    if (bus.claim && !bus.claim(bus.ctx)) return false;
    Xfer x{ tx, rx, n };
    const bool ok = bus.transfer(bus.ctx, x);
    if (bus.release) bus.release(bus.ctx);
    return ok;
}

void setSdioAddr(uint32_t addr) { s_sdioAddr = addr; }

bool adoptSdio(const SdioOps& sdio, BusOps& bus) {
    if (!sdio.cmd52 || !sdio.cmd53) return false;
    s_sdio = sdio;
    s_sdioOn = true;
    memset(&bus, 0, sizeof bus);
    bus.claim = sdioClaim;
    bus.release = sdioRelease;
    bus.transfer = sdioTransfer;
    bus.read8 = sdioRead8;
    bus.write8 = sdioWrite8;
    bus.ctx = sdio.ctx;
    return true;
}

bool bindSpi(const SpiPins& pins, BusOps& bus) {
    memset(&bus, 0, sizeof bus);
#if defined(ARDUINO)
    if (pins.sck < 0 || pins.miso < 0 || pins.mosi < 0 || pins.cs < 0) return false;
    s_spi = pins;
    if (!s_spi.hz) s_spi.hz = 10000000;
    SPI.begin(s_spi.sck, s_spi.miso, s_spi.mosi, -1);
    pinMode(s_spi.cs, OUTPUT);
    digitalWrite(s_spi.cs, HIGH);
    if (s_spi.reset >= 0) { pinMode(s_spi.reset, OUTPUT); digitalWrite(s_spi.reset, HIGH); }
    if (s_spi.busy >= 0) pinMode(s_spi.busy, INPUT);
    if (s_spi.irq >= 0) pinMode(s_spi.irq, INPUT);
    s_spiOn = true;
    bus.claim = spiClaim;
    bus.release = spiRelease;
    bus.transfer = spiTransfer;
    bus.read8 = spiRead8;
    bus.write8 = spiWrite8;
    bus.reset = spiReset;
    bus.busy = spiBusy;
    bus.ctx = &s_spi;
    return true;
#else
    (void)pins;
    return false;
#endif
}

bool bindSdio(const SdioPins& pins, BusOps& bus) {
    // The SDIO host controller is the porter's. Pins are recorded only so a
    // board file can name them; nothing here claims the SDMMC peripheral,
    // which on several of these boards is the display or the SD card.
    memset(&bus, 0, sizeof bus);
    (void)pins;
    return false;
}

}  // namespace HalowBus
#endif
