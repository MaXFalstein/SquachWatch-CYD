// SquachWatch-CYD — Signature 27 pod, the part that touches pins.
//
// The frame decoders stay free of the hardware. This is the UART, the
// I2C knob, the microSD card and the handoff port, compiled only into
// env:signature27-p4-pod. batteryState() is what the home screen's lava
// lamp calls; boardBatteryLine() is the SYSTEM page's BATTERY row.
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace Sig27 {

bool begin();
void tick(uint32_t nowMs);

// uiClearSetBatterySource: false until a fresh gauge sample says a cell
// is present. `charging` is the supervisor's flag, not a guess from current.
bool batteryState(uint8_t& pct, bool& charging);

// Sniffer and mesh hooks. They copy into a ring; tick() is what writes
// the card, so a radio task never touches the filesystem.
void noteWifi(const uint8_t* frame, uint16_t len, uint16_t origLen, int8_t rssi, uint8_t channel);
void noteBle(const uint8_t* payload, uint16_t len, int8_t rssi);
void noteMesh(const char* sender, const char* text, int16_t rssi);

// Whole degrees and the short turn since the previous sample. The UI
// does not have to use it; nothing is wired until something registers.
typedef void (*KnobHook)(int16_t degrees, int16_t deltaDeg, uint32_t nowMs);
void setKnobHook(KnobHook fn);

}  // namespace Sig27

void boardBatteryLine(char* out, size_t n);
