// SquachWatch-CYD — which radio sits beside the ESP32-P4.
//
// The Tab5 (and the CrowPanel P4) ship an ESP32-C6 on SDIO. -DCOMPANION_ESP32_S31=1
// builds the same host against an ESP32-S31 coprocessor instead. The sniff
// protocol does not change: tools/tab5-c6/squach_sniff.c still forwards
// promiscuous frames on ESP-Hosted's custom-message channel. What changes is
// the bus and which radios the silicon actually has.
//
// ESP32-S31 has no SDIO slave (ESP-Hosted 3.1.0; the datasheet's SD/MMC block
// is a host). ESP-Hosted reaches it over SPI full-duplex, SPI half-duplex, or
// UART. This header picks SPI full-duplex. The P4 Arduino core in this repo
// bundles an ESP-Hosted 2.12.13 host compiled for SDIO. Its header declares
// the SPI calls; the library does not link them. The S31 build leaves the
// link down until -DCOMPANION_HOST_SPI=1 on a SPI-built host.
// docs/ESP32_S31_COMPANION.md has the versions.
//
// The P4 core's ESP-Hosted header declares the SPI config calls even when the
// library was built for SDIO only, and those symbols are not linked. The S31
// bring-up therefore does not call them unless the build also passes
// -DCOMPANION_HOST_SPI=1, which means the host library really is the SPI one
// (ESP-Hosted >= 3.1.0). Defining that flag against the SDIO library fails
// the link on purpose.
//
// A capability bit means the silicon has the radio. A hook value says whether
// this image can turn it on:
//   OFF   the companion does not have it
//   SHIM  the silicon has it; this SDK / host stack does not drive it yet
//   READY the call that enables it is compiled in
// Silence is not a claim. A hello from an image built before the capability
// trailer does not turn on BLE 5.4 or Bluetooth Classic.
#pragma once
#include <stdint.h>

#if defined(COMPANION_ESP32_S31) && defined(COMPANION_ESP32_C6)
#error "select one radio companion"
#endif

/* Macros, not enumerators: squach_sniff.c and tab5_radio.cpp gate on these
 * with #if, and the preprocessor replaces an enumerator with 0. */
#define COMPANION_ID_ESP32_C6   1
#define COMPANION_ID_ESP32_S31  2

#define COMPANION_CAP_WIFI6      (1u << 0)  /* 802.11ax, 2.4 GHz */
#define COMPANION_CAP_BLE_5_4    (1u << 1)  /* Bluetooth LE 5.4 */
#define COMPANION_CAP_BT_CLASSIC (1u << 2)  /* BR/EDR */
#define COMPANION_CAP_PROMISC    (1u << 3)  /* squach_sniff promiscuous capture */

#define COMPANION_BUS_SDIO 1
#define COMPANION_BUS_SPI  2  /* full duplex */
#define COMPANION_BUS_UART 3

#define COMPANION_HOOK_OFF   0
#define COMPANION_HOOK_SHIM  1
#define COMPANION_HOOK_READY 2

/* BLE 5.4 features named in the ESP32-S31 datasheet (pre-release v0.6).
 * HOST_FEATURES stays 0: NimBLE on the P4 core is the LE scanner, and it
 * does not speak these. Defining COMPANION_BLE54_HOST_READY before that
 * stack exists is a build error. */
#define COMPANION_BLE54_PAWR      (1u << 0)  /* periodic advertising with responses */
#define COMPANION_BLE54_ENC_ADV   (1u << 1)  /* encrypted advertising data */
#define COMPANION_BLE54_SUBRATE   (1u << 2)  /* connection subrating */
#define COMPANION_BLE54_PWR_CTRL  (1u << 3)
#define COMPANION_BLE54_LE_AUDIO  (1u << 4)  /* isochronous channels, BIS and CIS */
#define COMPANION_BLE54_DIRECTION (1u << 5)  /* AoA / AoD */
#define COMPANION_BLE54_SILICON_FEATURES \
    (COMPANION_BLE54_PAWR | COMPANION_BLE54_ENC_ADV | COMPANION_BLE54_SUBRATE | \
     COMPANION_BLE54_PWR_CTRL | COMPANION_BLE54_LE_AUDIO | COMPANION_BLE54_DIRECTION)
#define COMPANION_BLE54_HOST_FEATURES 0

/* Classic features the S31 datasheet lists and this host does not drive.
 * ACL / SCO / SSP are the three a later BR/EDR host would start with. */
#define COMPANION_BT_CLASSIC_ACL (1u << 0)
#define COMPANION_BT_CLASSIC_SCO (1u << 1)
#define COMPANION_BT_CLASSIC_SSP (1u << 2)
#define COMPANION_BT_CLASSIC_SILICON_FEATURES \
    (COMPANION_BT_CLASSIC_ACL | COMPANION_BT_CLASSIC_SCO | COMPANION_BT_CLASSIC_SSP)
#define COMPANION_BT_CLASSIC_HOST_FEATURES 0

#if defined(COMPANION_BLE54_HOST_READY)
#error "COMPANION_BLE54_HOST_READY needs a host stack that speaks BLE 5.4 features; see docs/ESP32_S31_COMPANION.md"
#endif
#if defined(COMPANION_BT_CLASSIC_HOST_READY)
#error "COMPANION_BT_CLASSIC_HOST_READY needs an ESP-Hosted dual-mode enable; see docs/ESP32_S31_COMPANION.md"
#endif

/* Espressif's ESP32-S31 test board on the ESP32-P4-Function-EV-Board,
 * SPI full-duplex (ESP-Hosted getting-started). These are not the Tab5's
 * C6 SDIO pins. Override any of them with -D on the build line. */
#ifndef COMPANION_S31_PIN_SCLK
#define COMPANION_S31_PIN_SCLK 6       /* S31 GPIO20 D0 -> P4 GPIO6, SPI CLK */
#endif
#ifndef COMPANION_S31_PIN_MOSI
#define COMPANION_S31_PIN_MOSI 2       /* S31 GPIO21 D1 -> P4 GPIO2 */
#endif
#ifndef COMPANION_S31_PIN_MISO
#define COMPANION_S31_PIN_MISO 22      /* S31 GPIO22 D2 -> P4 GPIO22 */
#endif
#ifndef COMPANION_S31_PIN_CS
#define COMPANION_S31_PIN_CS 4         /* S31 GPIO23 D3 -> P4 GPIO4 */
#endif
#ifndef COMPANION_S31_PIN_HANDSHAKE
#define COMPANION_S31_PIN_HANDSHAKE 21 /* S31 GPIO24 CLK -> P4 GPIO21 */
#endif
#ifndef COMPANION_S31_PIN_DATA_READY
#define COMPANION_S31_PIN_DATA_READY 5 /* S31 GPIO19 -> P4 GPIO5 */
#endif
#ifndef COMPANION_S31_PIN_RESET
#define COMPANION_S31_PIN_RESET 3      /* S31 EN -> P4 GPIO3 */
#endif

#if defined(COMPANION_ESP32_S31)
#define COMPANION_CHIP_ID       COMPANION_ID_ESP32_S31
#define COMPANION_CHIP_NAME     "ESP32-S31"
#define COMPANION_SLAVE_TARGET  "esp32s31"          /* idf.py --preview set-target esp32s31 */
#define COMPANION_LOG_TAG       "s31"
#define COMPANION_BUS           COMPANION_BUS_SPI
#define COMPANION_SDK_GA        0
#define COMPANION_BUILD_CAPS \
    (COMPANION_CAP_WIFI6 | COMPANION_CAP_BLE_5_4 | COMPANION_CAP_BT_CLASSIC | COMPANION_CAP_PROMISC)
#else
#define COMPANION_CHIP_ID       COMPANION_ID_ESP32_C6
#define COMPANION_CHIP_NAME     "ESP32-C6"
#define COMPANION_SLAVE_TARGET  "esp32c6"
#define COMPANION_LOG_TAG       "c6"
#define COMPANION_BUS           COMPANION_BUS_SDIO
#define COMPANION_SDK_GA        1
#define COMPANION_BUILD_CAPS    (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC)
#endif

/* Bytes in front of the capability trailer: char tag[16], u8 sniffing, u8 sensing.
 * Hosts that predate the trailer read the tag and the sniffing byte and stop.
 * The trailer is appended, little-endian, like every other packed word on this link. */
#define COMPANION_HELLO_CAPS_OFF 18

typedef struct __attribute__((packed)) {
    uint8_t  chip;          /* COMPANION_ID_* */
    uint8_t  bus;           /* COMPANION_BUS_* */
    uint16_t caps;          /* COMPANION_CAP_* */
    uint8_t  sdk_ga;        /* 1 when this image's target is GA */
    uint8_t  wifi6_hook;    /* COMPANION_HOOK_* */
    uint8_t  ble54_hook;
    uint8_t  classic_hook;
} companion_hello_caps_t;

static inline const char *companion_chip_name(uint8_t id) {
    if (id == COMPANION_ID_ESP32_S31) return "ESP32-S31";
    if (id == COMPANION_ID_ESP32_C6) return "ESP32-C6";
    return "unknown";
}

static inline const char *companion_bus_name(uint8_t bus) {
    if (bus == COMPANION_BUS_SDIO) return "SDIO";
    if (bus == COMPANION_BUS_SPI) return "SPI";
    if (bus == COMPANION_BUS_UART) return "UART";
    return "unknown";
}

static inline const char *companion_hook_name(uint8_t hook) {
    if (hook == COMPANION_HOOK_OFF) return "off";
    if (hook == COMPANION_HOOK_SHIM) return "shim";
    if (hook == COMPANION_HOOK_READY) return "ready";
    return "unknown";
}

/* What THIS image can do. The slave writes these into the hello trailer.
 * WIFI_PROTOCOL_11AX comes from esp_wifi.h on a real IDF build and is absent
 * from the desk-test stand-in, which is how the shim stays honest. */
static inline uint8_t companion_wifi6_hook(void) {
#if (COMPANION_BUILD_CAPS & COMPANION_CAP_WIFI6) == 0
    return COMPANION_HOOK_OFF;
#elif defined(WIFI_PROTOCOL_11AX)
    return COMPANION_HOOK_READY;
#else
    return COMPANION_HOOK_SHIM;
#endif
}

static inline uint8_t companion_ble54_hook(void) {
#if (COMPANION_BUILD_CAPS & COMPANION_CAP_BLE_5_4) == 0
    return COMPANION_HOOK_OFF;
#else
    return COMPANION_HOOK_SHIM;
#endif
}

static inline uint8_t companion_classic_hook(void) {
#if (COMPANION_BUILD_CAPS & COMPANION_CAP_BT_CLASSIC) == 0
    return COMPANION_HOOK_OFF;
#else
    return COMPANION_HOOK_SHIM;
#endif
}

static inline void companion_fill_hello_caps(companion_hello_caps_t *c) {
    c->chip = (uint8_t)COMPANION_CHIP_ID;
    c->bus = (uint8_t)COMPANION_BUS;
    c->caps = (uint16_t)COMPANION_BUILD_CAPS;
    c->sdk_ga = (uint8_t)COMPANION_SDK_GA;
    c->wifi6_hook = companion_wifi6_hook();
    c->ble54_hook = companion_ble54_hook();
    c->classic_hook = companion_classic_hook();
}

/* build_caps is the firmware's own profile. known is whether the slave sent
 * a trailer. An old image advertises nothing: keep Wi-Fi 6 promiscuous
 * capture (both companions share that path) and do not invent the rest.
 * A trailer is masked by the build, so a C6 firmware ignores a Classic bit
 * it was not compiled to drive. */
static inline uint16_t companion_effective_caps_for(uint16_t build_caps, int known, uint16_t slave_caps) {
    if (!known) return (uint16_t)(build_caps & (COMPANION_CAP_WIFI6 | COMPANION_CAP_PROMISC));
    return (uint16_t)(slave_caps & build_caps);
}

static inline uint16_t companion_effective_caps(int known, uint16_t slave_caps) {
    return companion_effective_caps_for((uint16_t)COMPANION_BUILD_CAPS, known, slave_caps);
}

/* The host's view of one hook. The build cap gates it; the slave's own byte
 * says whether that image compiled the enable in. No trailer means SHIM when
 * the silicon has the radio (we have not seen the slave promise it) and OFF
 * when the silicon does not. */
static inline uint8_t companion_host_feature_hook(int known, uint8_t slave_hook, uint16_t cap_bit) {
    if (((uint16_t)COMPANION_BUILD_CAPS & cap_bit) == 0) return COMPANION_HOOK_OFF;
    if (!known) return COMPANION_HOOK_SHIM;
    return slave_hook;
}

static inline uint32_t companion_ble54_silicon_features(void) {
#if (COMPANION_BUILD_CAPS & COMPANION_CAP_BLE_5_4)
    return COMPANION_BLE54_SILICON_FEATURES;
#else
    return 0;
#endif
}

static inline uint32_t companion_classic_silicon_features(void) {
#if (COMPANION_BUILD_CAPS & COMPANION_CAP_BT_CLASSIC)
    return COMPANION_BT_CLASSIC_SILICON_FEATURES;
#else
    return 0;
#endif
}
