// SquachWatch-CYD — MaX's Signature 27 rear-replacement pod.
//
// An ESP32-P4 in the phone's rear shell. It scans out through a Lattice
// CrossLink-NX (LIFCL-40) MIPI DSI bridge, reads the pack from an
// MSPM0L1306 that sits on a TI BQ27Z846 fuel gauge, logs captures to a
// microSD card, and hands those files to Sailfish OS on the SM8975 over
// a UART (or the P4's USB serial, if that build flag is on).
//
// Every pin and every DSI number below is a bring-up default. None of
// them has been measured on this pod. Override any of them with -D on
// the build line; docs/SIGNATURE27_P4_POD.md says what each one feeds.
//
// The app still draws the Tab5's 640x360 frame and the blit still
// expects a 720x1280 framebuffer, so the DSI active area matches that
// until a real panel timing replaces it. The porch, lane rate and pixel
// clock are the part that belongs to the CrossLink-NX bridge.
#pragma once

// Feature flags. Set one to 0 to leave that block out of the pod port
// without taking the decoder, the frame format or the other blocks with it.
#ifndef SIG27_FEAT_DSI
#define SIG27_FEAT_DSI 1
#endif
#ifndef SIG27_FEAT_KNOB
#define SIG27_FEAT_KNOB 1
#endif
#ifndef SIG27_FEAT_SUPERVISOR
#define SIG27_FEAT_SUPERVISOR 1
#endif
#ifndef SIG27_FEAT_SD
#define SIG27_FEAT_SD 1
#endif
#ifndef SIG27_FEAT_HANDOFF
#define SIG27_FEAT_HANDOFF 1
#endif
#ifndef SIG27_FEAT_GNSS
#define SIG27_FEAT_GNSS 1
#endif

// Supervisor transport. 0 is UART (the supervisor pushes gauge frames, and
// answers a poll). 1 is I2C: the P4 is master and reads one fixed gauge
// frame per sample. The frame bytes are the same either way.
#ifndef SIG27_SUPER_USE_I2C
#define SIG27_SUPER_USE_I2C 0
#endif

// Also accept handoff frames on the USB console. Off by default: the
// console is text, and a binary frame mixed into it is miserable to read.
// The phone link is the dedicated UART below.
#ifndef SIG27_HANDOFF_ON_USB
#define SIG27_HANDOFF_ON_USB 0
#endif

// A gauge sample older than this is not a battery any more. The lava lamp
// hides and the SYSTEM row says NO GAUGE, rather than freezing the last
// percent from a supervisor that has gone quiet.
#ifndef SIG27_SUPER_STALE_MS
#define SIG27_SUPER_STALE_MS 10000u
#endif

// ---- Pins (bring-up defaults, not a schematic) ---------------------------
// Supervisor UART: P4 TX -> MSPM0 RX, P4 RX <- MSPM0 TX. 8N1.
#ifndef SIG27_SUPER_UART_TX
#define SIG27_SUPER_UART_TX 4
#endif
#ifndef SIG27_SUPER_UART_RX
#define SIG27_SUPER_UART_RX 5
#endif
#ifndef SIG27_SUPER_UART_BAUD
#define SIG27_SUPER_UART_BAUD 115200
#endif
// I2C shared by the TMAG5273 knob and, when SIG27_SUPER_USE_I2C is set,
// the MSPM0L1306. 7-bit addresses.
#ifndef SIG27_I2C_SDA
#define SIG27_I2C_SDA 7
#endif
#ifndef SIG27_I2C_SCL
#define SIG27_I2C_SCL 8
#endif
#ifndef SIG27_SUPER_I2C_ADDR
#define SIG27_SUPER_I2C_ADDR 0x48
#endif
#ifndef SIG27_KNOB_ADDR
#define SIG27_KNOB_ADDR 0x35
#endif
// microSD, 1-bit SDMMC. CLK / CMD / D0.
#ifndef SIG27_SD_CLK
#define SIG27_SD_CLK 43
#endif
#ifndef SIG27_SD_CMD
#define SIG27_SD_CMD 44
#endif
#ifndef SIG27_SD_D0
#define SIG27_SD_D0 39
#endif
// GNSS module UART, NMEA in on RX.
#ifndef SIG27_GNSS_RX
#define SIG27_GNSS_RX 21
#endif
#ifndef SIG27_GNSS_TX
#define SIG27_GNSS_TX 20
#endif
#ifndef SIG27_GNSS_BAUD
#define SIG27_GNSS_BAUD 9600
#endif
// Sailfish handoff UART. These are the Tab5 M5-Bus pins, so the pod build
// does not also probe for a Monster C5 on them.
#ifndef SIG27_HANDOFF_TX
#define SIG27_HANDOFF_TX 37
#endif
#ifndef SIG27_HANDOFF_RX
#define SIG27_HANDOFF_RX 38
#endif
#ifndef SIG27_HANDOFF_BAUD
#define SIG27_HANDOFF_BAUD 115200
#endif

// ---- CrossLink-NX / P4 DSI timing ----------------------------------------
// Active area is the framebuffer the blit already writes (portrait, as the
// Tab5 glass is wired). Porches are a placeholder video mode, not a panel's
// datasheet. lane Mbps must clear the raw RGB565 bit rate; 1200 does, with
// a little left for DSI packet overhead. See signature27_dsi.
#ifndef SIG27_DSI_H_RES
#define SIG27_DSI_H_RES 720
#endif
#ifndef SIG27_DSI_V_RES
#define SIG27_DSI_V_RES 1280
#endif
#ifndef SIG27_DSI_HSYNC
#define SIG27_DSI_HSYNC 20
#endif
#ifndef SIG27_DSI_HBP
#define SIG27_DSI_HBP 40
#endif
#ifndef SIG27_DSI_HFP
#define SIG27_DSI_HFP 40
#endif
#ifndef SIG27_DSI_VSYNC
#define SIG27_DSI_VSYNC 4
#endif
#ifndef SIG27_DSI_VBP
#define SIG27_DSI_VBP 12
#endif
#ifndef SIG27_DSI_VFP
#define SIG27_DSI_VFP 20
#endif
#ifndef SIG27_DSI_LANES
#define SIG27_DSI_LANES 2
#endif
#ifndef SIG27_DSI_LANE_MBPS
#define SIG27_DSI_LANE_MBPS 1200
#endif
#ifndef SIG27_DSI_FPS
#define SIG27_DSI_FPS 60
#endif
// P4 D-PHY supply. The CrowPanel notes that the wrong LDO (LDO4 at 3.3 V)
// takes the radio down; this stub does not switch a rail on. 2500 mV is
// the usual D-PHY voltage, written here so the bring-up log shows it.
#ifndef SIG27_DSI_LDO_MV
#define SIG27_DSI_LDO_MV 2500
#endif

// One capture file stops growing at this size. Delete it from the phone
// and the next frame starts a new one.
#ifndef SIG27_CAP_MAX_BYTES
#define SIG27_CAP_MAX_BYTES (2u * 1024u * 1024u)
#endif

// Host-handoff payload ceiling. A STREAM response is one chunk of at most
// this many bytes plus its small header; FETCH of a larger file tells the
// phone to stream.
#ifndef SIG27_HANDOFF_CHUNK
#define SIG27_HANDOFF_CHUNK 240
#endif
