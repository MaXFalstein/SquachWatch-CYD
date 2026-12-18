// SquachWatch-CYD — MIPI DSI timing for the Signature 27's CrossLink-NX.
//
// The ESP32-P4 is the DSI host. The Lattice LIFCL-40 is the bridge in
// front of the panel. Nothing here programs the PHY: the pod has not
// been on a bench, and a guessed lane rate written into the hardware
// is how a board gets warm for no picture. valid() is the check the
// bring-up log prints, and the numbers the eventual esp_lcd_dsi setup
// should copy.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "signature27_p4_pod.h"

namespace Sig27Dsi {

struct Timing {
    uint16_t hRes;
    uint16_t vRes;
    uint16_t hSync;
    uint16_t hBack;
    uint16_t hFront;
    uint16_t vSync;
    uint16_t vBack;
    uint16_t vFront;
    uint8_t  lanes;      // 1..4
    uint16_t laneMbps;   // per-lane HS rate the config claims
    uint8_t  fps;
    uint16_t ldoMv;      // D-PHY rail, recorded only; not switched
};

inline Timing defaults() {
    Timing t;
    t.hRes = SIG27_DSI_H_RES;
    t.vRes = SIG27_DSI_V_RES;
    t.hSync = SIG27_DSI_HSYNC;
    t.hBack = SIG27_DSI_HBP;
    t.hFront = SIG27_DSI_HFP;
    t.vSync = SIG27_DSI_VSYNC;
    t.vBack = SIG27_DSI_VBP;
    t.vFront = SIG27_DSI_VFP;
    t.lanes = SIG27_DSI_LANES;
    t.laneMbps = SIG27_DSI_LANE_MBPS;
    t.fps = SIG27_DSI_FPS;
    t.ldoMv = SIG27_DSI_LDO_MV;
    return t;
}

// Pixel clock the porches imply, in Hz. Blanking is included, because a
// DSI video-mode host clocks the blanking too.
uint32_t pixelClockHz(const Timing& t);
// Minimum per-lane Mbps for RGB565 at that clock: ceil(pclk * 16 / lanes / 1e6).
// This is the raw pixel bit rate. It does not add DSI packet overhead.
uint32_t laneMbpsMin(const Timing& t);
// False when a field cannot describe a mode (no lanes, zero active, lane
// rate under the raw bit rate). `why` may be null.
bool valid(const Timing& t, const char** why);
// One line for the boot log. Returns bytes written, not counting the nul.
int describe(char* out, size_t n, const Timing& t);

}  // namespace Sig27Dsi
