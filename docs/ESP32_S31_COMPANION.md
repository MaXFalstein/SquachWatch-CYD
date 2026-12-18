# ESP32-S31 as the P4's radio companion

The Tab5 build (`[env:tab5]`) is an ESP32-P4 with no radio of its own and an
ESP32-C6 beside it. `[env:tab5-s31]` is that same app, built for an
**ESP32-S31** coprocessor instead of the C6. The flag is
`-DCOMPANION_ESP32_S31=1`. Nothing in the LoRa layer is involved.

This was checked by compiling `[env:tab5]` and `[env:tab5-s31]`, and by the
host unit tests plus the sniff desk test. No S31 board was on the bench.
Do not flash `[env:tab5-s31]` onto a Tab5 and expect the onboard C6 to answer:
that C6 is wired to SDIO, and this build will not speak SDIO to it.

## What the silicon is

From Espressif's ESP32-S31 datasheet (pre-release v0.6) and the product page:

| | ESP32-C6 (the Tab5's radio) | ESP32-S31 |
|---|---|---|
| Wi-Fi | Wi-Fi 6, 2.4 GHz | Wi-Fi 6 (802.11ax), 2.4 GHz |
| Bluetooth LE | BLE 5 | Bluetooth 5.4 (LE), including PAwR, encrypted advertising data, connection subrating, LE Power Control, LE Audio (BIS/CIS), direction finding |
| Bluetooth Classic | no | yes (BR/EDR: ACL, SCO/eSCO, SSP) |
| 802.15.4 | yes | yes (Thread / Zigbee). Not driven by this change |
| Coprocessor bus | SDIO (what the Tab5 uses), also SPI and UART | **SPI full-duplex, SPI half-duplex, or UART. No SDIO slave** |

The SD/MMC block in the datasheet is an SD host. ESP-Hosted 3.1.0 says the
same thing in its changelog: "add ESP32-S31 as co-processor on SPI
full-duplex, SPI half-duplex and UART. ESP32-S31 has no SDIO slave."

So the promiscuous capture is preserved, and the bus under it is not. Capture
is a custom message on ESP-Hosted (`squach_sniff.c`). That message does not
care whether the bytes crossed SDIO or SPI. The C6 build keeps the SDIO pins
and the SDIO bring-up exactly as they were.

## Build

```bash
pio run -e tab5-s31
```

The env extends `[env:tab5]` and adds `-DCOMPANION_ESP32_S31=1`. It does
**not** embed `tools/tab5-c6/c6_radio.bin`. That file is C6 firmware.
`Tab5Radio::imageSize()` is 0 on this build, and a missed hello does not
offer a radio update. Writing the C6 blob to an S31 is not a recovery path.

`include/radio_companion.h` is the whole selection: chip id, slave target
name (`esp32s31`), bus, capability bits, hook state, and the SPI pin
defaults. Override a pin with `-DCOMPANION_S31_PIN_SCLK=...` (and the
matching `MOSI`, `MISO`, `CS`, `HANDSHAKE`, `DATA_READY`, `RESET` macros).

The default pins are Espressif's S31 test board on the P4-Function-EV-Board
(ESP-Hosted getting-started, SPI full-duplex), not the Tab5's C6 wiring
(CLK 12, CMD 13, D0–D3 11/10/9/8, reset 15):

| S31 silk | P4 GPIO | SPI full-duplex |
|---|---|---|
| D0 (GPIO20) | 6 | CLK |
| D1 (GPIO21) | 2 | MOSI |
| D2 (GPIO22) | 22 | MISO |
| D3 (GPIO23) | 4 | CS |
| CLK (GPIO24) | 21 | handshake |
| GPIO19 | 5 | data ready |
| EN | 3 | reset |

## Why the link stays down on this core

`[env:tab5]` uses pioarduino `55.03.312-1` (Arduino core 3.3.12 / ESP-IDF
5.5.5). That core bundles **ESP-Hosted host 2.12.13, compiled for SDIO**.
The header still declares `esp_hosted_spi_set_config()` and
`INIT_DEFAULT_HOST_SPI_CONFIG()` (which calls
`esp_hosted_get_default_spi_config()`). Those symbols are not in the SDIO
library, so calling them fails the link. The S31 bring-up does not call
them unless the build also passes `-DCOMPANION_HOST_SPI=1`, and that flag
is for a host library that was actually built for SPI. It does not run the
Tab5 SDIO sequence against a chip that cannot answer it.

When a newer core ships an SPI host, pass `-DCOMPANION_HOST_SPI=1`. The
same function fills the pin struct (including reset) and then uses the
existing `esp_hosted_init()` / `esp_hosted_connect_to_slave()` handshake,
the same hello, and the same sniff commands. No second sniffer.

## Capability bits and hooks

`COMPANION_BUILD_CAPS` is what this firmware was compiled to know about.
The slave appends a `companion_hello_caps_t` after the old hello (16-byte
tag, sniffing byte, sensing byte — 18 bytes, then the trailer). A host that
predates the trailer ignores the extra bytes. A slave that predates it does
not send them, and the host then keeps Wi-Fi 6 promiscuous capture only.

| Bit | C6 build | S31 build |
|---|---|---|
| `COMPANION_CAP_WIFI6` | on | on |
| `COMPANION_CAP_PROMISC` | on | on |
| `COMPANION_CAP_BLE_5_4` | off | on (silicon). Hook is **shim** |
| `COMPANION_CAP_BT_CLASSIC` | off | on (silicon). Hook is **shim** |

Hook values are `OFF`, `SHIM`, or `READY`.

- **Promiscuous Wi-Fi.** `CMD_SNIFF` / `CHANNEL` / `HOP` and the frame event
  are unchanged. Management frames the detector reads still go over whole
  (up to 600 bytes). Data frames are still the 24-byte header, one per
  source per two seconds. HE beacons are management frames, so they already
  take that path. When the Wi-Fi header defines `WIFI_PROTOCOL_11AX` (it
  does on ESP-IDF, it does not in the desk-test stand-in), turning sniff on
  also sets the station protocol to 11b|11g|11n|11ax. A failure there is
  logged and sniff still starts. That is the Wi-Fi 6 hook. Until the macro
  exists the hook is `SHIM` and capture does not wait on it.
- **BLE 5.4.** `Tab5Radio::bleBegin()` is still
  `esp_hosted_bt_controller_init()` and `_enable()`, then NimBLE. That is
  the LE controller the C6 already uses. The 5.4 features (PAwR, encrypted
  advertising data, subrating, LE power control, LE Audio, direction
  finding) are listed by `Tab5Radio::ble54SiliconFeatures()` and none of
  them are claimed by the host (`ble54HostFeatures()` is 0,
  `ble54Hook()` is `SHIM`). Defining `COMPANION_BLE54_HOST_READY` before a
  stack that speaks them is a compile error.
- **Bluetooth Classic.** `Tab5Radio::btClassicBegin()` returns false and
  says why. ESP-Hosted 2.12.13's Bluetooth API on this core is the LE
  controller enable. Classic HCI is in ESP-Hosted **3.1.0** ("BLE and
  Classic BT (BR/EDR) over hosted HCI"). Bluedroid on a dedicated HCI UART
  needs ESP-IDF commit `64018e19824` (**v6.2** or later). This firmware's
  host is NimBLE, which is LE only. `COMPANION_BT_CLASSIC_HOST_READY` is
  the same kind of compile error until that call exists.
  `classicSiliconFeatures()` lists ACL, SCO, and SSP for the S31 build and
  nothing for the C6 build.

`Tab5Radio::caps()` is the build profile masked by whatever the slave
advertised. `wifi6Hook()`, `ble54Hook()`, and `btClassicHook()` are the
host's view of those three.

## Slave image

There is no `s31_radio.bin` in the tree, and this env will not invent one.

When ESP-IDF and ESP-Hosted can build the target:

1. ESP-Hosted **>= 3.1.0**, slave target `esp32s31`
   (`idf.py --preview set-target esp32s31`).
2. Start from that version's slave example, not from the 2.12.13 tree
   `tools/tab5-c6/build_image.sh` uses. The C6 image has to stay 2.12.13
   because that is the host in the Tab5 core. The S31 slave has to match
   the host it will actually talk to, which is a newer one.
3. Copy in `squach_sniff.c` and `include/radio_companion.h`, and compile
   the slave with `-DCOMPANION_ESP32_S31=1`.
4. Apply `tools/tab5-c6/slave_sdkconfig.defaults.esp32s31`. The peer-data
   lines are real (the sniff extension needs them). The S31 board, SPI,
   and Classic lines are comments until that component's Kconfig has the
   symbols — uncomment only what menuconfig offers.
5. Set `CONFIG_ESP_HOSTED_S31_DEV_BOARD=y` on the slave and on the host.
6. Hello must answer `squach-sniff 2` plus the capability trailer. The
   host checks the tag the same way it does for the C6, then reads the
   trailer when it is there.

`tools/tab5-c6/build_s31_image.sh` is that recipe as a script. It exits
without writing a binary when the preview target or ESP-Hosted 3.1 tree
is not on the machine.

## Tests

`test/companion_caps_test.cpp` is the C6 profile (the default, no flag).
`test/companion_s31_test.cpp` is the same header built with
`-DCOMPANION_ESP32_S31=1`. `tools/tab5-c6/test/sniff_test.c` is the frame
decisions, run twice: once as the C6, once as the S31 with
`WIFI_PROTOCOL_11AX` defined so the protocol hook has to fire and the
beacon still has to be forwarded. `make -C test` runs all three.
