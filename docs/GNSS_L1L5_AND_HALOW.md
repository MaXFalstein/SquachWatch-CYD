# Dual-band L1+L5 GNSS and MM8108 Wi-Fi HaLow

Two optional builds on top of the GPS code that already ships. Neither flag
is set on a board environment in the flasher, so a normal `cyd`, `twatch-s3`
or `tdeck-plus` image is unchanged.

```
pio run -e gnss-l1l5-halow
```

That environment is `cyd-gps` plus both flags. It compiles. It has not been
run on a receiver or on an MM8108.

| Flag | What it turns on |
| --- | --- |
| `-DGNSS_DUAL_BAND_L1_L5=1` | NMEA 4.11 GSV signal IDs, UBX-NAV-PVT / NAV-SIG, and a receiver profile |
| `-DGNSS_L1L5_PROFILE=n` | `0` u-blox F9, `1` u-blox M10-L5 / F10 (the default), `2` ZED-X20P, `3` Quectel LC29H |
| `-DHALOW_MM8108=1` | Channel plan, passive scan, beacon hook, SPI/SDIO transport |
| `-DHALOW_REGION=n` | `0` US, `1` EU, `2` UK, `3` AU, `4` JP |
| `-DHALOW_SPI_SCK` and `MISO`, `MOSI`, `CS` | Claim an SPI bus. Leave them unset and the panel's bus is not touched |
| `-DHALOW_BUS_SDIO=1` | Name SDIO as the bus. The controller is not started in this tree |

## L1+L5 GNSS

`src/gnss.cpp` is still the MIA-M10Q parser: GGA, RMC, GSV, the fix, the sky.
With the flag off, the extra calls in that file are empty. With the flag on,
`src/gnss_l1l5.cpp` keeps the band metadata and accepts UBX on the same UART.

### Signals

NMEA 4.11 puts a hex signal id in the last GSV field. The ids this build
treats as the L1+L5 set:

| Talker | L1 | L5 |
| --- | --- | --- |
| GP GPS | `1` L1C/A | `7` L5-I, `8` L5-Q |
| GA Galileo | `7` E1 (L1-BC) | `1` E5a |
| GB / BD BeiDou | `1`–`4` B1I / B1Q / B1C / B1A | `5` B2a. `6`, `7` and `B` (B2b, B2 a+b, B2I) count as L5 but not as B2a |
| GQ QZSS | `1` L1C/A | `7` / `8` L5 |
| GL GLONASS | `1` / `2` L1 | none |

`Gnss::sky()` stays a satellite count. For a talker that sends a signal id,
the number kept is the busiest signal of that talker, so one satellite on L1
and L5 is not counted twice. The per-signal counts are `GnssL1L5::signals()`:
`gpsL1`, `gpsL5`, `galE1`, `galE5a`, `bdsB1`, `bdsB2a`.

UBX on the same port:

- **UBX-NAV-PVT** (`0x01 0x07`) sets the fix the way a GGA does, when `fixType`
  is 2D, 3D or GNSS+DR and `gnssFixOk` is set. Horizontal accuracy is the
  PVT's `hAcc` in millimetres, rounded to the fix's metre field. A confirmed
  UTC date and time sets the epoch.
- **UBX-NAV-SIG** (`0x01 0x43`) is the per-signal C/N0. A block counts when
  C/N0 is non-zero and `qualityInd` is at least 4 (code locked). Ionospheric
  model 8 is the dual-frequency flag. UBX signal ids are the u-blox ones:
  GPS L1C/A `sigId` 0 and L5 `6`/`7`, Galileo E1 `0`/`1` and E5a `3`/`4`,
  BeiDou B1I `0`/`1`, B1C `5`/`6`, B2a `7`/`8`.

### What the UI and the log show

- `Gnss::status()` gains a suffix, ` L1`, ` L5` or ` L1+L5`, once a signal
  id has been seen. `FIX 8 SATS` is unchanged until then. Settings and the
  watch's GPS line use that string.
- Diagnostics draws `BAND:` from `GnssL1L5::format()`, for example
  `L1+L5 3D GPS+GAL+BDS`.
- `GPS STATUS` on the serial console prints `band:`, the horizontal accuracy
  in millimetres, and whether a dual-frequency ionospheric model was seen.
- On a `CYD_GPS` build the SD detection row gains six columns after the fix:
  `fix,bands,constellations,ggaQuality,hAccMm,dualFreqIono`. WiGLE rows are
  not changed; WiGLE's own columns stay as they are.

### Profiles

`GnssL1L5::config(profile, bus, buf, n)` fills `buf` with the bytes to write.
The host writes them after a sentence has proved the baud (`gnssL1L5Write`
in `main.cpp`), and again if the port is reopened. The u-blox frames are
CFG-VALSET in the **RAM** layer only, so a power cycle drops them and the
host sends them again. Each group is its own frame: a module that does not
know a later key NAKs that frame and keeps the earlier one.

| Profile | Frames |
| --- | --- |
| u-blox M10-L5 / F10 | L1 (GPS L1C/A, Galileo E1, BeiDou B1I, NMEA 4.11, NAV-PVT and NAV-SIG rates), then L5 (GPS L5, Galileo E5a, BeiDou B1C and B2a) |
| u-blox F9 | The L1 frame, then L2C / E5b / B2I, then the L5 frame as a best effort. An F9P has no L5 and will NAK that last frame |
| ZED-X20P | L1, then L5, then L2C / E5b / B2I. E6 is left at the module's own default |
| Quectel LC29H | `$PAIR066,1,0,1,1,1,0` (GPS, Galileo, BeiDou, QZSS; GLONASS off, it has no L5), GGA/GSV/RMC at 1 Hz, and `$PQTMCFGCNST` for firmware that speaks PQTM instead of PAIR. An LC29H dual-band part tracks L1+L5 for those constellations on its own |

`Bus::Uart`, `Bus::I2c` and `Bus::Spi` select the u-blox message-rate keys
(UART1, DDC, SPI). The payload is otherwise the same bytes. On a u-blox DDC
port, write them to the module's I2C address as the UART would write them.
The LC76G on `ws-c5-35-gps` is not that port, and the profile is not written
there.

Keys below are the published u-blox CFG-VALSET ids (F10 SPG 6.00 for the
L1/L5 set; the L2/E5b/B2 ids are the same generation's database).

| Key | Id |
| --- | --- |
| CFG-SIGNAL-GPS_L1CA_ENA | `0x10310001` |
| CFG-SIGNAL-GPS_L2C_ENA | `0x10310003` |
| CFG-SIGNAL-GPS_L5_ENA | `0x10310004` |
| CFG-SIGNAL-GAL_E1_ENA | `0x10310007` |
| CFG-SIGNAL-GAL_E5A_ENA | `0x10310009` |
| CFG-SIGNAL-GAL_E5B_ENA | `0x1031000a` |
| CFG-SIGNAL-BDS_B1_ENA | `0x1031000d` |
| CFG-SIGNAL-BDS_B2_ENA | `0x1031000e` |
| CFG-SIGNAL-BDS_B1C_ENA | `0x1031000f` |
| CFG-SIGNAL-BDS_B2A_ENA | `0x10310028` |
| CFG-NMEA-PROTVER | `0x20930001` = 42 (NMEA 4.11) |

## MM8108 Wi-Fi HaLow

`src/halow_mm8108.cpp` is the channel plan and the passive scan.
`src/halow_transport.cpp` is the host bus. There is no association, no
transmit, and no firmware in this repository.

### Firmware, which this tree does not contain

An MM8108 does not run without two binaries from Morse Micro:

1. The transceiver firmware.
2. A board configuration file (BCF) for that module.

The MM-IoT-SDK ships both as `.mbin` under `framework/morsefirmware`, loaded
by `morselib`. The Linux driver
([MorseMicro/morse_driver](https://github.com/MorseMicro/morse_driver)) loads
the same bytes from
[morse-firmware](https://github.com/MorseMicro/morse-firmware). The porting
guide (MM_APPNOTE_45) is the description of the HAL this transport matches:
claim the bus, transfer, reset, busy. Chip id `0x0809` is MM8108B2, read from
the SDK's chip-id register. That register address is not copied here;
`HalowBus::readChipId(bus, reg)` takes the address the SDK port uses.

Do not commit those blobs into SquachWatch. They are Morse Micro's.

### Bus

SPI is mode 0, MSB first, the host as master, and the bus is not shared.
`HalowBus::bindSpi` programs that only when `HALOW_SPI_SCK`, `MISO`, `MOSI`
and `CS` are all set. A raw SPI transfer is not a register read; the SDK's
framing does that on top of `transfer()`. `read8` / `write8` are the SDIO
CMD52 path.

SDIO is the other bus the chip supports (`morsemicro,mm8108` in the Linux
driver). `HalowBus::bindSdio` does not start a controller: on these boards
the SDMMC peripheral is often the display or the card. A porter fills
`SdioOps` (CMD52 and CMD53) and calls `adoptSdio`.

`Halow::bringUp()` logs the region and that the firmware is external. With
no pins set, it does not call `SPI.begin`.

### Channels

1 MHz channels are what a passive scan dwells on. Centers:

| Region | Band | 1 MHz channels | First center | Last center |
| --- | --- | --- | --- | --- |
| US | 902–928 MHz | 1–26 | 902.5 | 927.5 |
| EU | 863–868 MHz | 1–5 | 863.5 | 867.5 |
| UK | 863–870 MHz | 1–7 | 863.5 | 869.5 |
| AU | 915–928 MHz | 1–13 | 915.5 | 927.5 |
| JP | 920.5–928 MHz | 1–7 | 921.0 | 927.0 |

2/4/8 MHz channels are in the same table where the occupied bandwidth stays
inside the band. `Halow::channel()` returns false when it would not.
`scanStart` / `scanPoll` / `scanCurrent` walk the 1 MHz list.
`scanNote` parses an 802.11 beacon (frame control `0x80`, BSSID in address 3,
SSID element 0, DS element 3) into a ring of eight and calls the hook. A
truncated information element is rejected. The scan never transmits; retuning
the radio is the SDK's job, using `scanCurrent()` as the channel to dwell on.

## Tests

```
make -C test
```

`gnss_l1l5_test` feeds NMEA and UBX and checks the profiles' checksums and
keys. `halow_mm8108_test` checks the channel edges, a beacon, a fake chip id
and a CMD53 round trip. `gnss_test` is still the L1 parser without the flag.
