# Daikin FWT fan coil — CN_WIR to Zigbee bridge (ESP32-H2)

Native Zigbee control of Daikin **FWT** hydronic fan coils (tested on **FWT04CATNMV1**) through
the wired-remote connector **CN_WIR**, the one used by the MERCA/Netware wall controller.
Home Assistant (ZHA) gets on/off, set-point, mode, fan speed, swing, sleep and the room
temperature, always as **confirmed by the unit**, never as an optimistic guess.

![The bridge board](hardware/images/board.jpg)

The PCB (`hardware/`) and the ESP32-H2 firmware (`firmware/`) are tested on the unit, powered
from its own 12 V: see [Tested](#tested).

## Repository layout

| Path | Contents |
|---|---|
| `firmware/` | ESP-IDF project (ESP32-H2): CN_WIRED driver (RMT) + Zigbee router |
| `binaries/` | Ready-to-flash firmware (see [Flashing without ESP-IDF](#flashing-without-esp-idf)) |
| `hardware/` | EasyEDA Pro schematic and PCB (`.epro2`), images, netlist |
| `ha/` | ZHA quirk (`fancoil_quirk.py`): entity names, uptime sensor |
| `tools/` | Web Bluetooth pages: firmware update and live log over BLE |
| `docs/` | Protocol description (`PROTOCOL.md`) |

## CN_WIR connector (JST PH 2.0 mm, 5 pins)

| Pin | Function |
|---|---|
| 1 | 5 V reference |
| 2 | Data **to** the unit (pulled up to 5 V inside the unit, active low) |
| 3 | GND |
| 4 | Data **from** the unit (5 V TTL, idle high) |
| 5 | ~12 V supply — never connect it to a GPIO or a logic analyzer |

| CN_WIR on the FWT04CATNMV1 board (pin 1 on the left) | Solder side (pins 5 → 1) |
|---|---|
| ![CN_WIR connector](hardware/images/cn_wir_connector.jpg) | ![CN_WIR solder side](hardware/images/cn_wir_pinout.jpg) |

In the solder-side photo the labels are from the unit's side: **TX** = pin 4 (data from the
unit), **RX** = pin 2 (data to the unit).

> **Safety:** on some boards the CN_WIR ground is not isolated from mains. Check it before
> connecting anything earthed (PC, USB). Once installed, use the Bluetooth tools instead of USB.

## Hardware

![Schematic](hardware/schematic.png)

| PCB (27.3 × 39.6 mm) |
|---|
| ![PCB](hardware/PCB.png) |

The design files `hardware/SCHEMATIC.epro2` and `hardware/PCB.epro2` are **EasyEDA Pro**
projects; `hardware/netlist.net` is the exported netlist. The interface to the unit follows the
one of the [Faikout](https://codeberg.org/RevK/ESP32-Faikout) board (MOSFETs on both data lines),
redrawn and adapted; the power stage uses the TPS62933 values of its datasheet (SLUSEA4D).

The ESP32-H2 antenna sticks out of the board edge, so there is no copper under it. Note: the two
22 µF output capacitors sit about 1 mm from the start of the antenna; check LQI/RSSI in ZHA.

### Connector to the unit — CN1 (JST PH 2.0 mm, 5 pins)

Same pin order as CN_WIR: use a cable with a **PHR-5 housing on both ends, pin 1 to pin 1**.

| CN1 pin | Signal | On the board |
|---|---|---|
| 1 | 5 V reference | only to R3 (not fitted) |
| 2 | Data to the unit | drain of Q1 |
| 3 | GND | GND |
| 4 | Data from the unit | gate of Q2 |
| 5 | ~12 V | jumper H2 pin 1 |

### Installation

The board plugs into CN_WIR with a 5-wire PH cable and sits inside the unit, next to the main
board, powered from the unit's 12 V (jumper H2 on 12V).

![Board installed in the fan coil](hardware/images/installed.jpg)

### Power — jumper H2

| Jumper | Power source |
|---|---|
| H2 1–2 (**12V**) | ~12 V from CN_WIR pin 5 |
| H2 2–3 (**USB**) | VBUS of the USB-C connector |

H2 pin 2 feeds the TPS62933 input (3.8–30 V), so both work. With the jumper on 12V the USB-C
connector can still be used for flashing and logs: its VBUS is then not connected, but **GND is
always common** — see the safety note above.

### Main parts

| Ref | Part | Function |
|---|---|---|
| U3 | ESP32-H2-MINI-1-N4 | MCU, Zigbee and Bluetooth LE, 4 MB flash |
| U1 | TPS62933DRLR (SOT-583) | Synchronous buck → 3.3 V, PFM at light load, 500 kHz (RT open), EN open |
| L2 | Bourns SRN4026-4R7M | 4.7 µH buck inductor |
| R6 / R7 | 31.6 kΩ / 10 kΩ 1% | Feedback divider: 0.8 V × (1 + 31.6/10) ≈ 3.33 V |
| C15, C2 | 10 µF 50 V, 100 nF | Buck input |
| C6, C7 | 22 µF 25 V X5R 1206 (TMK316BBJ226ML) | Buck output |
| C3 / C5 | 100 nF / 33 nF | Bootstrap / soft start (~5 ms) |
| Q1 | 2N7002 | TX: gate from GPIO4 (R9 100 kΩ to GND), drain on the line to the unit |
| Q2 | 2N7002 | RX: gate on the line from the unit (R4 100 kΩ to GND), drain to GPIO5 (R8 10 kΩ to 3.3 V) |
| R3 | 10 kΩ, **not fitted** | Optional pull-up from the 5 V reference to the line to the unit (the FWT already has one inside) |
| CN1 | JST PH 5 pins (XY-B5B-PH-K-S) | Cable to CN_WIR |
| H2 | 3-pin header + jumper | Power source selection (12V / USB) |
| USB | USB4105-GF-A-120 | USB-C: ESP32-H2 native USB (flashing and logs), optional power through H2 |
| SW1 / SW2 | push buttons | BOOT (GPIO9) / RESET (EN) |
| LED | yellow LED + R21 1 kΩ | Status LED (GPIO22) |

Both data lines are inverted by the MOSFETs: GPIO4 high = line low; line high (idle) = GPIO5
low. The firmware handles this (`CNW_RX_INVERTED` in `firmware/main/config.h`).

### GPIO map

| GPIO | Function |
|---|---|
| 4 | TX → Q1 gate |
| 5 | RX ← Q2 drain |
| 8 | 10 kΩ pull-up (strapping pin) |
| 9 | BOOT button: hold 5 s = Zigbee factory reset |
| 22 | Status LED |
| 26 / 27 | USB D− / D+ (22 Ω series) |

## Protocol in short

Active-low pulse-distance coding: sync low 2.6 ms, start high 1 ms, 64 bits LSB-first
(300 µs low, then 400 µs high = 0 / 1000 µs high = 1), then a trailer (300 µs low, 16 ms high,
2 ms low). Checksum = nibble sum. The unit sends one status frame per second; the controller
answers **after** the unit's frame. A command is applied only after **3 identical accepted
frames**; the unit then sends ~5 room-temperature reports and the updated status (8–9 s in
total). Full details and measurements: [docs/PROTOCOL.md](docs/PROTOCOL.md).

Based on the CN_WIRED reverse engineering of [Faikout](https://codeberg.org/RevK/ESP32-Faikout)
and on the FWT-GT variant found by
[davideciarmiello/esphome-daikin-cnwired](https://github.com/davideciarmiello/esphome-daikin-cnwired)
(dry mode `0x20`, sleep, remote-control flag `0x40`).

## Zigbee endpoints (ZHA)

Manufacturer `Scavenrage`, model `FancoilCNWired`, router, joins on any channel (11–26).
The firmware version is in the Basic cluster, attribute `0x4000` (`sw_build_id`).

| EP | Cluster | Home Assistant | Values |
|---|---|---|---|
| 1 | On/Off | Accensione (power) | |
| 1 | Private `0xFF11`, attribute `0x0000` | Uptime (diagnostic sensor, needs the quirk) | seconds since boot, sent every 5 minutes |
| 2 | Analog Output | Number "Set-point" | 16–30 °C, step 1 |
| 3 | Analog Output | Number "Modo" | 1 cool, 2 heat, 3 fan only, 4 dry |
| 4 | Analog Output | Number "Ventola" | 1 auto, 2 low, 3 medium, 4 high, 5 quiet, 6 turbo |
| 5 | Temperature Measurement | Room temperature | from the unit's reports |
| 6 | On/Off | Swing | |
| 7 | On/Off | Sleep | |
| 8 | On/Off | Rispondi sempre (reply mode B) | off by default, saved in NVS |
| 9 | Binary Input | Unità collegata (unit link) | no frame for 10 s = off |
| 20–23 | On/Off | BLE / PROG / RESCRED / LOG | maintenance, see [Maintenance](#maintenance) |

![Device page in ZHA](hardware/images/zha_device.png)

- **No climate entity on purpose:** mode and fan speed are numbers, so that only valid
  combinations exist and the entity list stays short.
- A value is written to HA only when the unit confirms it. After a command from HA the old
  state coming from the bus is ignored until the command is confirmed, cancelled (change from
  the IR remote) or given up (`CNW_CMD_MAX_SENDS` sends or `CNW_CMD_TIMEOUT_MS`); then HA gets
  the real state.
- The firmware sends every value to the coordinator itself, on each change and again every
  5 minutes. It does not rely on the automatic attribute reports of the Zigbee stack: in
  esp-zigbee-lib 2.0.5 they stop after 24.8 days of uptime (2^31 ms).
- Out-of-range or non-integer numbers are ignored and the entity goes back to the real value.
- A mode the remote does not offer (auto, `0x08`) is not exposed: if the unit reports it, the
  Number "Modo" keeps its last value and the log shows it.
- **Room temperature:** the unit sends it only while it processes a command (reply mode A),
  so it updates only after a command. In reply mode B it updates continuously.

### Reply modes (EP8)

- **A (default):** the bridge transmits only when there is a command, answering
  status frames until the unit confirms. The IR remote keeps working.
- **B ("rispondi sempre"):** with no command pending, the bridge answers every status frame
  with the current state ("status confirm"), like the real wall controller and the ESPHome
  component. The unit then sends status frames about every 2.5 s and room temperature reports
  continuously. To answer the reports too, as Faikout does, set `CNW_ECHO_ON_REPORTS` to 1 in
  `config.h`.

### Coordinator offline

The bridge pings the coordinator every 5 minutes. If it stays unreachable for 6 consecutive
attempts (≈ 4–5 minutes, e.g. Home Assistant switched off or the USB stick unplugged), the
bridge goes into deep sleep for 3 s and restarts **keeping the Zigbee credentials**: at boot the
stack rejoins with the stored network data, and the cycle repeats every ≈ 5 minutes until the
coordinator is back. No re-pairing is needed. The credentials are erased only by a factory reset
(BOOT held 5 s, RESCRED switch, BLE erase command) or when the stack reports the invalid short
address 0xFFFF after steering.

### ZHA quirk

`ha/fancoil_quirk.py` names the switches, the room temperature and the maintenance switches,
and adds the Uptime sensor.
It also matches devices flashed with older firmware, which report the manufacturer
`Handmade!` until they are paired again.
Copy it into your custom quirks folder (`zha: custom_quirks_path:` in `configuration.yaml`)
and restart Home Assistant. Without it the device works the same, with generic names.

## Maintenance

Four virtual switches in Home Assistant: **BLE** (EP20) restarts in Bluetooth update mode
for 10 minutes (`tools/ble_update.html`), **PROG** (EP21) restarts in serial download mode,
**RESCRED** (EP22) erases the Zigbee credentials, **LOG** (EP23) streams the log over Bluetooth
(`tools/ble_log.html`). BLE device names: `Fancoil-XXXX` and `FancoilLog-XXXX`.

## Status LED

| Pattern | Meaning |
|---|---|
| Fast blink (100 ms) | Starting |
| Double blink every 2 s | Searching for a Zigbee network |
| Single blink every 5 s | Operational |
| 3 fast blinks every 3 s | No frame from the unit for 10 s |
| Steady on | Factory reset in progress |

## Building

ESP-IDF **v5.5.6**, target `esp32h2`.

```bash
cd firmware
idf.py set-target esp32h2
idf.py build
idf.py -p COMx flash monitor
```

The first build downloads `espressif/esp-zigbee-lib` 2.0.x (`main/idf_component.yml`).

First flash of a new module: with an empty flash the chip keeps rebooting and Windows reports
"device descriptor request failed". Plug the USB cable in while holding **BOOT**: the COM port
appears and the board can be flashed.

Status line on the serial console every 30 s: frames received, commands sent/confirmed/failed.

## Flashing without ESP-IDF

The `binaries/` folder contains the firmware **v1.0.1**, built with ESP-IDF 5.5.6 and esp-zigbee-lib 2.0.5,
flashed through the board's USB-C connector (ESP32-H2 native USB, no USB-serial adapter needed).
Checksums are in `binaries/SHA256SUMS.txt`.

| File | Offset | Use |
|---|---|---|
| `fancoil-cnwired-full.bin` | `0x0` | **First installation**: bootloader + partition table + app in one file |
| `bootloader.bin` | `0x0` | Separate parts (same content as the full image) |
| `partition-table.bin` | `0x8000` | |
| `ota_data_initial.bin` | `0x10000` | |
| `fancoil_cnwired.bin` | `0x20000` | **Update** of a board that is already installed (application only); also the file for the Bluetooth update |

> **Note:** the full image also overwrites the `nvs` area, so the Zigbee pairing is erased:
> the board must be paired again in ZHA. To update a board that is already working, flash
> only `fancoil_cnwired.bin` at `0x20000`, or use the Bluetooth update.

**Option 1 — browser (Chrome or Edge, no installation)**

1. Open [ESP Tool (esptool-js)](https://espressif.github.io/esptool-js/) and click **Connect**,
   choosing the board's USB port.
2. Add the file and its offset from the table above (`fancoil-cnwired-full.bin` at `0x0`
   for a first installation).
3. Click **Program**, then reset the board.

**Option 2 — esptool (Python)**

```
pip install esptool
esptool.py --chip esp32h2 --port COMx write_flash 0x0 fancoil-cnwired-full.bin
```

Update only:

```
esptool.py --chip esp32h2 --port COMx write_flash 0x20000 fancoil_cnwired.bin
```

If the board does not enter download mode automatically, use the **PROG** switch in Home
Assistant, or hold BOOT (GPIO9) while pressing RESET. On a new module with an empty flash,
plug the USB cable in while holding BOOT (see [Building](#building)).

## Tested

On an FWT04CATNMV1 with the final PCB, powered from the unit's 12 V:

- MOSFET interface (inverted RX through Q2, TX through Q1), no checksum errors.
- Power on/off, set-point 16–30 °C, all four modes, all six fan speeds, swing, sleep.
- Mode and fan changes while the unit is off; several commands merged into one confirmation.
- Changes from the IR remote, also with reply mode B on; a pending command is cancelled when
  the remote changes the state.
- Room temperature reports, ZHA quirk, firmware update and log over Bluetooth.

Notes:

- In **fan only** mode the unit does not apply **quiet** and **turbo** (they work in cool mode):
  the command is given up after `CNW_CMD_MAX_SENDS` sends and Home Assistant gets the real fan
  speed back.
- In **reply mode B** status frames come about every 2.5 s instead of every second and the room
  temperature reports become continuous.

## Changelog

**v1.0.1**

- **Fix:** after 24.8 days of uptime Home Assistant no longer received the changes of power,
  swing and sleep (e.g. from the IR remote) until the board was restarted. These values are now
  sent explicitly by the firmware, like all the others.
- **New:** firmware version in the Basic cluster and Uptime diagnostic sensor (update the quirk too).

**v1.0.0** — first release.

## License

- Firmware, Home Assistant quirk and tools: MIT — see [LICENSE](LICENSE).
- Hardware (`hardware/`: schematic, PCB): CERN-OHL-P-2.0 — see [hardware/LICENSE](hardware/LICENSE).

The protocol knowledge comes from the projects linked above (Faikout, esphome-daikin-cnwired:
GPL-3.0); no code from them is included.
