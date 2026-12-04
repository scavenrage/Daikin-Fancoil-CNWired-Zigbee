# CN_WIRED protocol on the Daikin FWT (CN_WIR connector)

Measured on an **FWT04CATNMV1** with a logic analyzer, an Arduino test sketch and then the
final PCB. The encoding is the same as in [Faikout](https://codeberg.org/RevK/ESP32-Faikout)
and [esphome-daikin-cnwired](https://github.com/davideciarmiello/esphome-daikin-cnwired);
the FWT-specific parts (dry mode, sleep, remote-control flag) follow the latter.

## Connector

| Pin | Function | Measured |
|---|---|---|
| 1 | 5 V reference | 5 V; 2.1 kΩ to GND with the unit off |
| 2 | Data **to** the unit | 5 V idle; 12 kΩ to GND with the unit off (≈ 10 kΩ pull-up to the 5 V rail + 2.1 kΩ of the rail) |
| 3 | GND | |
| 4 | Data **from** the unit | 5 V TTL, idle high |
| 5 | ~12 V supply | never connect it to a GPIO or a logic analyzer |

With the unit on, pins 1 and 2 both read 5 V; the resistance to GND with the unit off tells
them apart.

## Physical layer

Active low, idle high, pulse-distance coding.

| Element | Unit (pin 4) | Nominal |
|---|---|---|
| Sync (low) | ~2620 µs | 2600 µs |
| Start (high) | ~1030 µs | 1000 µs |
| Space before each bit (low) | ~380 µs | 300 µs |
| Bit 0 (high) | ~407 µs | 400 µs |
| Bit 1 (high) | ~984 µs | 1000 µs |
| Trailer | low ~380 µs, high 16 ms, low 2 ms | idem |

- 64 bits = 8 bytes, **LSB first** in each byte.
- The unit sends one frame per second on its own, without polling.
- The controller answers **after** the unit's frame: the firmware starts 25 ms after the last
  bit of the unit (its trailer ends at ~18.5 ms).
- The final 2 ms low of the trailer comes after a 16 ms pause, so an RMT receiver with a
  shorter idle threshold sees it as a separate reception: it carries no data and is ignored.

## Checksum

Nibble sum, high nibble of byte 7; the low nibble is the frame type.

```c
uint8_t type = d[7] & 0x0F;
uint8_t crc = type;
for (int i = 0; i < 7; i++) crc += (d[i] >> 4) + (d[i] & 0x0F);
if (type > 1) crc = 0x0F - crc;
d[7] = (uint8_t)(crc << 4) | type;
```

## Frames from the unit

**Type 1 — status:**

| Byte | Meaning |
|---|---|
| 0 | Set-point in **BCD** (`0x21` = 21 °C) |
| 1–2 | `00 00` |
| 3 | Mode: `0x01` fan only, `0x02` cool, `0x04` heat, `0x08` auto (not on the remote), `0x20` dry; bit `0x10` = **off** (`0x12` = off in cool, `0x30` = off in dry) |
| 4 | Fan: `0x01` auto, `0x08` low, `0x04` medium, `0x02` high, `0x09` quiet, `0x03` turbo |
| 5 | `0x10` swing, `0x20` sleep, `0x40` last change came from the **IR remote**, `0x80` LED |
| 6 | `00` |
| 7 | checksum / type 1 |

Example: `25 00 00 12 01 40 00 01` = off, cool, 25 °C, fan auto, last change from the remote.

**Type 0 — room temperature report:** byte 0 = room temperature in BCD
(`24 80 00 00 00 00 00 E0` = 24 °C); the meaning of `0x80` in byte 1 is unknown.

## Command frame (controller → unit), type 0

```
[0] set-point, BCD
[1] 0x04
[2] 0x50            (values used by the reference implementations)
[3] mode, same coding as status byte 3 (0x10 = off)
[4] fan, same coding as status byte 4
[5] specials: 0x70 when writing swing, 0x80 when writing the LED
[6] 0x10 | swing 0x01 | sleep 0x02 | LED 0x08
[7] checksum, type 0
```

Example: `21 04 50 02 02 00 10 10` = on, cool, 21 °C, fan high.

## Behaviour of the unit

- Without answers the unit sends only status frames, one per second.
- A command is applied only after **3 identical accepted frames**, sent as answers to
  consecutive status frames; one or two are never enough. Occasionally a frame is not
  accepted, so the firmware repeats the command until the status confirms it.
- After the third accepted frame the unit sends about 5 room temperature reports, then the
  updated status: about 8–9 s from the first frame to the confirmation.
- Answering the reports is not needed.
- If the controller answers only when it has a command, the IR remote keeps working.
- If the controller answers every status frame with the current state ("status confirm", as the
  original wall controller does), status frames come about every 2.5 s, room temperature
  reports become continuous and the IR remote still works.
- Mode and fan changes are accepted while the unit is off; the unit stays off.
- In fan only mode the unit does not apply quiet and turbo; they work in cool mode.
- The remote's clock and timers do not travel on the wire.
