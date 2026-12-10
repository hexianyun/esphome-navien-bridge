# Boiler Bridge Wiring Guide (ESP32-S3 + PC817 ×4 + 2-channel relay)

中文版：[WIRING.md](WIRING.md)

The bus has two wires: **line 1 (positive, +22 V)** and **line 2 (negative)**.
"Line 1 / line 2" below applies to both segments:
segment A = boiler main board ↔ module, segment B = module ↔ NR-15S thermostat.
The module touches the bus **only through optocouplers — there is no electrical
connection and no shared ground**.

## 1. Pin assignment (hard-coded in the firmware; change `navien.yaml` first)

| Function | GPIO | Connects to |
|---|---|---|
| RX_A, receive from main board | GPIO4 | PC817 #1 output |
| TX_A, transmit to main board | GPIO5 | PC817 #2 input |
| RX_B, receive from thermostat | GPIO6 | PC817 #3 output |
| TX_B, transmit to thermostat | GPIO7 | PC817 #4 input |
| Relay IN1 | GPIO15 | relay module IN1 (add a 10 kΩ pull-down to GND on the board) |
| Relay IN2 | GPIO16 | relay module IN2 (same 10 kΩ pull-down) |

The pull-downs are not optional: while the ESP32 is resetting its GPIOs float,
and the pull-downs guarantee the relays stay released = bypass.

## 2. Receive circuit (one per segment: #1 = A, #3 = B)

PC817 DIP-4: pin 1 = anode (dot/notch side), pin 2 = cathode,
pin 3 = emitter, pin 4 = collector.

- Line 1 → **4.7 kΩ** (1/4 W is fine) → PC817 pin 1
- PC817 pin 2 → line 2
- PC817 pin 4 → the matching RX GPIO, with a **10 kΩ pull-up to 3.3 V**
- PC817 pin 3 → ESP32 GND

Levels (the firmware is written for exactly this): bus high (22 V) turns the
optocoupler on and pulls the GPIO low; bus pulled low turns it off and the
GPIO goes high. **Verify this first on the bench** (see section 6).

## 3. Transmit circuit (one per segment: #2 = A, #4 = B)

- Matching TX GPIO → **330 Ω** → PC817 pin 1
- PC817 pin 2 → ESP32 GND
- PC817 pin 4 → line 1
- PC817 pin 3 → line 2

GPIO high → optocoupler on → line 1 is pulled towards line 2 (bus low = "1").
Each TX GPIO also gets a **10 kΩ pull-down to GND**, so a resetting or crashed
ESP32 can never hold the bus down.

## 4. Relay wiring (the fail-safe core)

Set both jumpers on the relay module to **COM-High (high-level trigger)**.
Module DC+ goes to 5 V, DC− to GND (shared supply and ground with the ESP32).

- Main-board line 1 → **COM1**; main-board line 2 → **COM2**
- **NC1** → thermostat-side line 1; **NC2** → thermostat-side line 2 (bypass path)
- **NO1** → module segment A line 1 (the pair wired to PC817 #1/#2)
- **NO2** → module segment A line 2
- Module segment B lines 1/2 → tied directly onto the thermostat-side
  line 1/2 nodes (always connected)

States: relays unpowered/released → COM connects to NC → thermostat wired
straight to the boiler (original system). Relays energized → COM connects to
NO → main board talks to module segment A, module segment B talks to the
thermostat, and the module forwards between them.
In bypass, the B-segment receiver still sits on the bus and listens
(≈4.4 mA), so monitoring in Home Assistant keeps working.

## 5. Power

5 V / 2 A USB supply → ESP32 5 V pin (or USB-C) + relay module DC+.
Both relays energized draw ≈140 mA; with ESP32 peaks, 1 A would do,
2 A is comfortable. Never power anything from the bus side (the 22 V bus
cannot feed a Wi-Fi board — forbidden).

## 6. Bench-test order (all must pass before connecting in series)

1. **Relays**: connect only 5 V and IN; drive the GPIOs high/low, listen for
   a clean engage/release, and check COM–NC / COM–NO continuity with a
   multimeter against this document.
2. **Receive polarity**: connect only segment B to the thermostat (leave the
   main-board side wired direct, no relays yet) and watch the ESPHome log:
   it should keep decoding frames (B13AC, setpoint frames). If nothing
   decodes, check PC817 orientation and the 4.7 kΩ resistor first; only then
   suspect inverted polarity.
3. **Transmit comparison**: hang a logic analyzer on the module's TX segment
   and compare the forwarded frames against the thermostat's originals bit
   by bit (sync ≈1000 µs, bit width ≈219.5 µs, 20-bit payload). They must
   match.
4. **Remote off / setpoint**: on the bench, turn "remote power allowed" off —
   the module should continuously send `CA3FF`. Enable "setpoint override"
   at 60 °C — the forwarded setpoint frame must be `B0341` (60 °C) with a
   correct checksum.
5. **Fail-safe**: with the module working, pull its 5 V — the relays must
   release immediately, thermostat and boiler must be directly connected
   again, and the boiler must keep working unaffected.

## 7. Display wiring (2.4" ST7789, 240×320, SPI, optional)

The display has 8 wires, all to the ESP32. **Power it from 3.3 V only —
5 V will kill it.**

| Display | Connects to |
|---|---|
| GND | ESP32 GND |
| 3V3 | ESP32 3.3 V |
| SCLK | GPIO12 |
| SDA (MOSI) | GPIO11 |
| RESET | GPIO8 |
| DC | GPIO9 |
| CS | GPIO10 |
| BLK (backlight) | GPIO14 (brightness/on-off from HA) |

The display shows water temperature (large), setpoint, state
(burning = orange / standby = green / off = grey) and module state
(inserted / bypass). If colors look inverted on your panel, set
`invert_colors: false` in the display section of `navien.yaml` and rebuild.

## 8. Known limitations (v1)

- When the thermostat panel itself is off, remote control is monitor-only;
  it cannot power the boiler on (the panel is sending `CA3FF`, and v1 does
  not forge the full power-on frame flow). With the panel on, remote
  power-off and setpoint changes work.
- "Burning" is a tentative heuristic: board-frame Cmd changing 0 → 4/5
  (observed during the 2026-12-04 sweep). Record live burning/standby
  traffic after installation to confirm, then finalize.
- 45 °C once appeared with a different frame, `BA396` (Data = temp + 105):
  the firmware recognises and rewrites both encodings; during bench tests,
  note whether the log shows `BA32D` or `BA396`.
