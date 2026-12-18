// SquachWatch-CYD — host bus for a Morse Micro MM8108, behind -DHALOW_MM8108=1.
//
// SPI mode 0 (CPOL 0, CPHA 0), MSB first, the host as master. SDIO is the
// other bus the chip supports. This is the porting surface the MM-IoT-SDK
// describes: claim the bus, transfer bytes, reset, busy. The register map
// and the firmware load live in that SDK, not here, so a raw SPI transfer is
// not a register read. read8/write8 are for a porter's SDIO CMD52 (or a test
// double). bindSpi() only wires the pins; it does not load firmware.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace HalowBus {

// MM8108B2, as the MM-IoT-SDK porting assistant prints it. The register
// address that holds it is the SDK's MORSE_REG_CHIP_ID; pass that address
// into readChipId(). It is not hard-coded here.
constexpr uint16_t MM8108B2_CHIP_ID = 0x0809;

struct Xfer {
    const uint8_t* tx;  // null: clock out zeros
    uint8_t*       rx;  // null: discard what comes back
    size_t         len;
};

struct BusOps {
    bool (*claim)(void* ctx);
    void (*release)(void* ctx);
    bool (*transfer)(void* ctx, const Xfer& x);
    bool (*read8)(void* ctx, uint32_t addr, uint8_t* out);
    bool (*write8)(void* ctx, uint32_t addr, uint8_t value);
    void (*reset)(void* ctx, bool asserted);  // optional
    bool (*busy)(void* ctx);                  // optional; true while the module holds BUSY
    void* ctx;
};

struct SpiPins {
    int8_t   sck = -1, miso = -1, mosi = -1, cs = -1;
    int8_t   irq = -1, reset = -1, busy = -1;
    uint32_t hz = 10000000;
};

struct SdioPins {
    int8_t clk = -1, cmd = -1, d0 = -1, d1 = -1, d2 = -1, d3 = -1;
    int8_t irq = -1, reset = -1;
};

// CMD52 is one byte. CMD53 is a block; `increment` walks the address.
struct SdioOps {
    bool (*cmd52)(void* ctx, bool write, uint32_t addr, uint8_t* byte);
    bool (*cmd53)(void* ctx, bool write, uint32_t addr, uint8_t* data, size_t n, bool increment);
    void* ctx;
};

struct Identify {
    bool     ok = false;
    uint16_t chipId = 0;
    bool     isMm8108 = false;
};

// Four little-endian bytes at `reg`, via read8. Claimed for the duration.
Identify readChipId(const BusOps& bus, uint32_t reg);

// claim, transfer, release. False when the bus has no transfer or claim fails.
bool exchange(const BusOps& bus, const uint8_t* tx, uint8_t* rx, size_t n);

// Wires CMD52 to read8/write8 and CMD53 to transfer (incrementing, from addr 0
// of the caller's buffer only — transfer() has no address, so CMD53 uses the
// address passed through the SdioOps ctx by adoptSdio's own transfer, which
// is a single shot at `addr` stored on the ops). For tests and for a porter
// who already has a CMD52/CMD53 implementation.
//
// transfer() on the resulting BusOps issues CMD53 at the address last passed
// to setSdioAddr(), default 0.
bool adoptSdio(const SdioOps& sdio, BusOps& bus);
void setSdioAddr(uint32_t addr);

// SPI: programs the Arduino SPI master when this is built for a board and the
// four data pins are set. On a host build, or with a pin left at -1, returns
// false and leaves the bus alone. SDIO's controller is not started here; the
// porter fills SdioOps and calls adoptSdio().
bool bindSpi(const SpiPins& pins, BusOps& bus);
bool bindSdio(const SdioPins& pins, BusOps& bus);

}  // namespace HalowBus
