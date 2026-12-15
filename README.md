# ESPHome Navien Bridge

**[中文说明](README.zh.md)**

An ESP32-S3 bridge that connects a **Navien Ace gas boiler** (with the wired
**NR-15S** room thermostat) to **Home Assistant**, by sitting in the middle of
the two-wire thermostat bus. It monitors water temperature and setpoint in
real time, and can remotely change the setpoint or switch the boiler off —
while the original thermostat keeps working exactly as before.

The bus protocol was reverse engineered with a logic analyzer (December 2026).
The boiler has no Wi-Fi and no official smart-home integration; this project
adds one without modifying the boiler or the thermostat.

> **Status (2026-12):** hardware built; both receive paths and the relay
> bypass/insert paths are bench-verified. Logic-analyzer comparison of the
> transmitted frames and the final in-series installation are still pending.
> Treat this as a work in progress.

## ⚠️ Safety first

- This device connects to a **gas appliance**. If you are not comfortable
  wiring and bench-testing it, do not install it.
- The thermostat bus carries **22 V DC** (power + data on the same pair).
  The module is connected to the bus **only through optocouplers** — never
  power the module from the bus, and never tie bus "line 2" to module GND.
- The design is fail-safe: two relays wire the thermostat straight to the
  boiler whenever the module is unpowered, crashed, or loses bus traffic.
  Bench-test everything (see `WIRING.en.md`, section 6) before connecting
  it in series with a live boiler.
- No warranty. You are responsible for compliance with local regulations.

## Features

- Live water temperature, setpoint, panel power state in Home Assistant
  (ESPHome native API — no cloud, no MQTT broker needed)
- Remote setpoint override (40–80 °C) and remote power-off from HA
- Store-and-forward MITM: frames pass through bit-exact unless an override
  is active; the physical thermostat keeps full local control
- Hardware fail-safe bypass via 2-channel relay (NC = original wiring)
- Firmware only inserts the module into the bus after it has seen healthy
  bus traffic for >3 s, and drops back to bypass automatically if traffic
  is lost for 10 s
- Optional 2.4" ST7789 color display (water temp, setpoint, state)
- Monitoring also works in bypass mode (the B-segment receiver always
  listens on the bus)

## How it works

```
 boiler main board                    bridge module                     NR-15S
   (GBC100B)              ESP32-S3 + 4× PC817 + 2-ch relay            thermostat
 ─── line 1/2 ──► COM1/COM2 ──┬─ NC1/NC2 ─────── direct bypass ──────┬── line 1/2
                              └─ NO1/NO2 ─► [A segment]               │
                                            RX #1 / TX #2             │
                                            RX #3 / TX #4             │
                                            [B segment] ══════════════╝
                                  (B segment is always attached to the
                                   thermostat-side pair and listens in)
```

Relays released = original system. Relays energized = the module forwards
every frame between the two segments and may rewrite setpoint frames or
substitute the OFF frame when remote control is active.

![Wiring overview](images/wiring-overview.png)

## Protocol

Reverse engineered from the NR-15S bus (Navien Ace 30K, main board GBC100B):

| Item | Value |
|---|---|
| Bus | 2 wires, 22 V DC, idle high, ≈200 ms request/response cycle |
| Sync | ≈1000 µs low + ≈1000 µs high |
| Data | 20 bits, ≈219.5 µs/bit, MSB first, **low = 1** |
| Layout | `[Cmd 4 bit][Checksum 4 bit][fixed 0x3][Data 8 bit]` |
| Checksum | `(Cmd + (Data>>4) + (Data&0xF)) & 0xF` ([periodic +1 observations](tests/README.md#capture-order-and-checksum-residuals)) |
| Cmd `0x0` (board → thermostat) | `Data` = current water temperature in °C |
| `B13AC` | thermostat keep-alive while ON |
| `CA3FF` | thermostat OFF frame |

Setpoint frames (thermostat → board), `B[checksum]3[temp in hex]`:

| °C | Frame | °C | Frame |
|---|---|---|---|
| 40 | `B5328` | 65 | `B0341` |
| 45 | `BA32D` | 70 | `B5346` |
| 50 | `B0332` | 75 | `BA34B` |
| 55 | `B5337` | 80 | `B0350` |
| 60 | `BA33C` | | |

## Hardware

| Part | Notes |
|---|---|
| ESP32-S3 dev board (N16R8) | DevKitC-1 form factor |
| PC817 optocoupler ×4 | DIP-4; RX ×2 + TX ×2 |
| Resistors | 4.7 kΩ ×2 (RX limit), 330 Ω ×2 (TX drive), 10 kΩ ×6 (pull-up/down) |
| 2-channel relay module | **5 V coil**, opto-isolated, high/low trigger selectable, jumpers set to **High** |
| 5 V / 2 A USB supply | powers ESP32 + relays (never the bus) |
| ST7789 2.4" 240×320 SPI display | optional |
| 50×70 mm perfboard | the author's build |

Full pinout and circuits: **[WIRING.en.md](WIRING.en.md)** (中文: [WIRING.md](WIRING.md))

## Home Assistant entities

| Entity | Type |
|---|---|
| Water temperature / Setpoint | sensor |
| Room temperature (optional DS18B20 on GPIO17) | sensor |
| Check for firmware update | button |
| Wi-Fi signal / IP address | sensor / text_sensor |
| Panel power / Burning* / Inserted | binary sensor |
| Insert / Setpoint override / Remote power allowed | switch |
| Remote setpoint (40–80 °C) | number |
| Display backlight | light |

\* "Burning" is a heuristic (board frame Cmd changes 0 → 4/5); to be
confirmed against a live boiler.

## Installation

1. Clone this repo (or reference it directly from ESPHome, see below).
2. First flash over USB: `esphome run navien.yaml` — later updates are OTA.
3. On first boot the device opens a `Navien Bridge` hotspot; join it and
   enter your Wi-Fi credentials. They are stored on the device and
   survive firmware updates.
4. Build and bench-test the hardware per `WIRING.en.md` **before** wiring
   it into the boiler bus.

Using the component straight from GitHub in your own ESPHome config:

```yaml
external_components:
  - source: github://hexianyun/esphome-navien-bridge
    components: [navien_bus]
```

### Firmware updates

From v1.1.0 the firmware can update itself online: the device checks
`firmware/manifest.json` (served via GitHub Pages) daily, or on demand
via the **Check Update** button in Home Assistant. When a newer version
is published, HA shows it on the **Firmware Update** entity — install
it from HA, no USB cable needed. Wi-Fi credentials entered via the
provisioning hotspot survive updates. To publish a
release, bump `project.version` in `navien.yaml`, build, refresh the
`.ota.bin` and its md5 in `firmware/manifest.json`, and push.

## Known limitations (v1)

- If the thermostat panel itself is off, the boiler can be monitored but
  not powered on remotely (v1 does not forge the full power-on frame flow).
  With the panel on, remote setpoint changes and remote power-off work.
- 45 °C has a second encoding (`Data = temp + 105`); the firmware
  recognises and rewrites both forms.
- Tested only on the author's boiler: **Navien Ace 30K, model
  L1G34-NAVIEN ACE30K** (manufactured 2017-11; rated heating output
  30 kW, natural gas 12T), with the NR-15S thermostat and GBC100B main
  board. Other Navien models using the NR-15S bus may work — reports
  welcome.

## License

MIT — see [LICENSE](LICENSE).

## Security notes (v1.4.0-dev)

The published firmware and this repository contain no private keys.
Per-device credentials must be provisioned locally and never committed:

- ESPHome API: enable `api: encryption: key:` with a per-device key in a
  local `secrets.yaml` (excluded from git) for self-built firmware.
- OTA: set `ota: password:` from the same local secrets file.
- Web server: set `web_server: auth: username/password:`; do not expose
  the device page through a tunnel without authentication — it can upload
  firmware and operate switches.
- Provisioning hotspot: set `wifi: ap: password:` for a per-device AP
  password; the open hotspot is only acceptable for first setup at home.

Trade-off: prebuilt release binaries cannot embed per-device secrets, so
authenticated builds are necessarily self-built from this source with a
local secrets file. The manifest/OTA update path stays as-is for the
public build.
