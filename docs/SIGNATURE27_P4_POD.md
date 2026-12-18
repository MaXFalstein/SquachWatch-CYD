# Signature 27 rear pod (ESP32-P4 + CrossLink-NX)

Compile-only bring-up for MaX's Signature 27 rear-replacement pod. An
**ESP32-P4** sits in the phone's rear shell, scans out through a **Lattice
CrossLink-NX LIFCL-40** MIPI DSI bridge, and reads the pack from an
**MSPM0L1306** that owns a **TI BQ27Z846** fuel gauge. Captures land on a
microSD card. Sailfish OS on the **SM8975** pulls them over a UART.

Nothing in this target has been run on that hardware. The timings, the pin
numbers and the fuel-gauge command numbers are defaults a bench can override
with `-D`. The host tests check the frames. The firmware build checks that
the pod still compiles on the same P4 app as the [Tab5](TAB5.md).

| | M5Stack Tab5 | Signature 27 pod |
|---|---|---|
| Main chip | ESP32-P4 | ESP32-P4 |
| Radio | ESP32-C6 over SDIO | the Tab5 path is still compiled; it stays down until an expander answers, which this pod does not have |
| Screen | 5" 1280×720, M5GFX programs DSI | same 640×360 draw and 720×1280 framebuffer, **DSI host not programmed** |
| Bridge | none | Lattice CrossLink-NX LIFCL-40, timings stubbed |
| Pack | not read | MSPM0L1306, framed, from a BQ27Z846 |
| Knob | none | TMAG5273 on I2C, a hook, not a touchscreen |
| Storage | SD not driven | microSD captures under `/sig27` |
| Host | USB console | UART handoff to Sailfish on the SM8975 |

## Build

Same toolchain as the Tab5 (pioarduino). From that PlatformIO home:

```bash
PLATFORMIO_CORE_DIR=~/.pioarduino pio run -e signature27-p4-pod
```

`[env:signature27-p4-pod]` extends `[env:tab5]` and adds
`-DSIGNATURE27_P4_POD=1`. `extra_script.py` patches TFT_eSPI for this env
the same way it does for `tab5`, and turns HUMAN SENSING on through the
C6 path. It is `status: compile` in `tools/boards.json`: CI builds it,
the flasher does not offer it.

Feature flags in `include/signature27_p4_pod.h`, each defaulting on:

| Flag | What it keeps |
|---|---|
| `SIG27_FEAT_DSI` | the timing block is always compiled; the flag is the documented switch |
| `SIG27_FEAT_KNOB` | TMAG5273 probe and poll |
| `SIG27_FEAT_SUPERVISOR` | MSPM0L1306 client and the battery lamp |
| `SIG27_FEAT_SD` | microSD mount |
| `SIG27_FEAT_HANDOFF` | Sailfish list/fetch/delete/stream |
| `SIG27_FEAT_GNSS` | NMEA UART into the existing GNSS parser, then GPX and CSV |
| `SIG27_SUPER_USE_I2C` | 0: UART. 1: the P4 reads one gauge frame over I2C |
| `SIG27_HANDOFF_ON_USB` | 0: dedicated UART. 1: frames on the USB console instead |

Set one to 0 on the `build_flags` line. Pin and timing macros in the same
header work the same way: `-DSIG27_SUPER_UART_TX=10` wins over the default.

## What comes up, and what does not

| | State |
|---|---|
| UI, 640×360 scaled into a 720×1280 framebuffer | Compiles. The blit is the Tab5's. Scanout is not started |
| Touch | No panel touch. `hasTouch()` is false |
| TMAG5273 knob | Polled when the chip answers `DEVICE_ID` 0x01. A hook receives degrees; nothing in the UI consumes it yet |
| Battery lamp and SYSTEM → BATTERY | Wired to the latest gauge frame. Hidden until a frame is fresh |
| Wi-Fi / BLE pcaps, GNSS track, mesh log | Written when those paths produce a frame and a card is mounted. Otherwise the same bytes sit in RAM until reboot |
| Sailfish handoff | Framed UART. No card: the RAM copies are what LIST returns |
| C6 radio, speaker, Wi-Fi update | Unchanged Tab5 behaviour: the radio looks for the Tab5 expander and gives up |

## CrossLink-NX DSI parameters

The P4 is the DSI source. The LIFCL-40 is the bridge. `Sig27Dsi::defaults()`
is the mode the boot log prints, and the mode `Sig27Dsi::valid()` accepts.
`Tab5Panel::begin()` on this board allocates the framebuffer and does **not**
call `esp_lcd` or M5GFX's panel probe.

Active area is 720×1280 because that is the framebuffer the blit already
writes (portrait, the Tab5's native orientation). It is not a measurement
of the pod's panel. Replace `SIG27_DSI_H_RES` / `SIG27_DSI_V_RES` only
together with the blit; a different active area and the Tab5 mapping will
not agree.

Default video mode (all `-D` overrides):

| | Value |
|---|---|
| H active / sync / back / front | 720 / 20 / 40 / 40 |
| V active / sync / back / front | 1280 / 4 / 12 / 20 |
| FPS | 60 |
| Lanes | 2 |
| Lane rate | 1200 Mbps |
| Pixel format | RGB565 (16 bits), what the framebuffer is |
| D-PHY rail | 2500 mV, **recorded only, not switched on** |

Pixel clock is `(hRes + hSync + hBack + hFront) * (vRes + vSync + vBack + vFront) * fps`.
For the defaults that is 820 × 1316 × 60 = 64,747,200 Hz.

The minimum lane rate is the raw RGB565 bit rate, blanking included:
`ceil(pixelClock * 16 / lanes / 1e6)`. For the defaults that is 1036 Mbps.
1200 leaves a little for DSI packet overhead and is still a stub: it is not
an eye diagram, and it is not a value the PHY has been set to. `valid()`
rejects a lane rate under that floor, a lane count outside 1..4, and an
empty active area.

The CrowPanel's note applies here too. The P4's LDO4 at 3.3 V, switched on
because a GPIO in the high bank was used, took that board's radio down.
This stub does not enable a rail. When the bench does program the D-PHY,
the rail to measure is the D-PHY one (the 2500 mV written above), not LDO4.

## MSPM0L1306 telemetry

The supervisor owns the BQ27Z846. The P4 never issues SMBus. It exchanges
the frame below on UART (default) or I2C.

UART defaults: TX GPIO 4, RX GPIO 5, 115200 8N1, on UART3. The supervisor
may push a gauge frame on its own. The P4 also sends a poll every two
seconds. I2C (`SIG27_SUPER_USE_I2C=1`): SDA 7, SCL 8, 7-bit address 0x48,
shared with the knob. One transaction writes the byte `0x10` and reads
exactly 18 bytes, one gauge frame.

CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0).
The check value of the ASCII string `123456789` is `0x29B1`. Multi-byte
fields are little-endian. The CRC covers version through the end of the
payload, not the leading SOF, so a receiver can hunt for `0xA5`.

```
0      SOF   0xA5
1      VER   0x01
2      LEN   payload length, 0..32
3      TYPE
4      SEQ
5      PAYLOAD[LEN]
5+LEN  CRC16, low byte first
```

| TYPE | Direction | Payload |
|---|---|---|
| `0x01` REQ | P4 → supervisor | empty. Send a gauge sample |
| `0x10` GAUGE | supervisor → P4 | 11 bytes, below |
| `0x7F` NAK | either way | 1 byte, a reason code |

Gauge payload:

| Offset | Field | Meaning |
|---|---|---|
| 0 | `soc` | 0..100, or 255 if the gauge gave none |
| 1..2 | `voltage_mV` | unsigned. Gauge `Voltage()` command `0x08` |
| 3..4 | `current_mA` | signed. Gauge `Current()` `0x0C`. Charge is positive |
| 5..6 | `decideg_C` | signed, 0.1 °C. Gauge `Temperature()` `0x06` is 0.1 K; the supervisor subtracts 2731 |
| 7..8 | `gauge_status` | raw `BatteryStatus()` `0x0A`, not interpreted |
| 9 | `flags` | bit0 charging, bit1 fault, bit2 full, bit3 discharging, bit4 cell present, bit5 soc valid |
| 10 | `fault` | 0, or a supervisor fault code |

Those command numbers are the bq27z746/bq27z846 family's standard commands.
Confirm them against the TRM for the exact gauge before the supervisor
firmware is frozen. A sample older than 10 seconds (`SIG27_SUPER_STALE_MS`)
is not a battery: the lava lamp hides and the SYSTEM row says `NO GAUGE`.
A fresh fault shows as `FAULT 12%`. Otherwise the row is `81% 4.12V +37mA`.

## TMAG5273 knob

I2C address `0x35` (TMAG5273A1) on the same bus as an I2C supervisor.
`DEVICE_ID` (`0x0D`) must read `0x01` or the knob stays idle.

The bring-up program, from the register map (SLYS047), not from a capture
on this board:

| Register | Value | What |
|---|---|---|
| `SENSOR_CONFIG_1` `0x02` | `0x30` | `MAG_CH_EN` bits 7:4 = 0x3, X and Y |
| `SENSOR_CONFIG_2` `0x03` | `0x04` | `ANGLE_EN` bits 3:2 = 0x1, X then Y |

`ANGLE_RESULT` (`0x19`, `0x1A`) is degrees times 16. `wholeDegrees()`
shifts the fraction off. `deltaDegrees()` is the short way around the
circle, so 350° to 10° is +20. `Sig27::setKnobHook()` receives the new
angle and that delta. Nothing in the UI is registered yet.

## microSD captures

1-bit SDMMC, CLK 43, CMD 44, D0 39, mounted at `/sd`. Files:

| File | Kind | Contents |
|---|---|---|
| `/sd/sig27/wifi.pcap` | 0 | classic pcap, link type 105, raw 802.11 as the sniffer delivered it. RSSI is not in this link type |
| `/sd/sig27/ble.pcap` | 1 | classic pcap, link type 256 (LE LL with PHDR). Channel byte 37 when the sniffer did not say, RSSI in the PHDR, advertising access address `0x8E89BED6`, then the advert payload |
| `/sd/sig27/track.gpx` | 2 | GPX 1.1 track. The footer is rewritten as points arrive, so a file pulled mid-walk still closes |
| `/sd/sig27/track.csv` | 3 | `time,lat,lon,alt_m` |
| `/sd/sig27/mesh.log` | 4 | one line: `YYYY-MM-DDTHH:MM:SSZ rssi sender text` |

Wi-Fi frames are taken in `onWifiFrame`, BLE adverts in the scanner's
`onDiscovered`, mesh text in `Lora::Msgs::note` after it has been cleaned.
GNSS is the pod's own UART (RX 21, TX 20, 9600), fed to the same NMEA
parser the watch uses. A file stops growing at 2 MB. Delete it from the
phone and the next frame starts again.

No card: the same names are kept in RAM (six files, 16 KB each) until
reboot. The GPX in RAM has a header and points and no closing tags; the
card path keeps the footer.

## Sailfish handoff

The phone link is UART1, TX 37, RX 38, 115200 8N1. Those are the Tab5
M5-Bus pins, so this build does not also probe for a Monster C5 there.
`SIG27_HANDOFF_ON_USB=1` moves the frames onto the USB console and off
the UART. The console is text otherwise; leave the flag off.

CRC-16/CCITT-FALSE, same polynomial as the supervisor, over every byte
before the CRC. Little-endian lengths. A bad CRC is dropped: there is no
error frame, because the sequence number would not be trustworthy.

```
0..1   'S' 'Q'
2      VER    0x01
3      OP
4      FLAGS  bit0 response, bit1 error, bit2 more follows
5..6   SEQ    echoed
7..8   LEN
9      PAYLOAD[LEN]
9+LEN  CRC16, low byte first
```

Names are one component, `[A-Za-z0-9._-]`, at most 64 characters. A slash,
`.` and `..` are `ERR_NAME` (3). The pod joins the name onto `/sd/sig27/`
and does not follow anything else.

| OP | Request payload | Response payload |
|---|---|---|
| 1 LIST | empty, or `uint16` start index | records: `uint8 kind, uint32 size, uint32 mtime, uint8 namelen, name`. `more` when the next index would return more |
| 2 FETCH | `uint8 namelen, name` | `uint8 kind, uint32 size, uint32 mtime, uint16 n, data[n]`. If the file is larger than the chunk, `n` is 0 and `more` is set: stream it |
| 3 DELETE | `uint8 namelen, name` | empty on success |
| 4 STREAM | `uint8 namelen, name, uint32 offset, uint16 max` | `uint32 offset, uint16 n, data[n]`. `more` while bytes remain |

Error responses set the error flag and carry one byte:

| Code | Meaning |
|---|---|
| 2 | unknown op, or a LIST/STREAM body of the wrong length |
| 3 | bad name |
| 4 | no such file |
| 5 | stream offset past the end |

The chunk on the pod is `SIG27_HANDOFF_CHUNK` (240). A longer STREAM `max`
is cut to what fits in that chunk after the 6-byte stream header.

The link is the cable to the phone. There is no authentication in this
version.

## Tests

`make -C test` builds `supervisor_mspm0_test` (CRC, gauge frame, knob
angle, DSI timing) and `host_handoff_test` (list, fetch, delete, stream,
pcap/GPX/CSV/mesh bytes). Both run on the host. They do not stand in for
a board.
