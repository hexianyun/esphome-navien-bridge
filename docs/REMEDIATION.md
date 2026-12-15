# Remediation status (v1.4.0-dev)

## Solved in software
- Decoder truncation (CA3FF) and trailing-0 loss: time-grid sampling.
- B13AC keep-alive misclassified as 67C setpoint: alt encoding restricted
  to legacy BA396/BB397, keep-alive excluded, rewrite uses direct
  encoding only.
- Inserted mode accepted frames without checksum: checksum gate added
  (AB300 is the only explicitly accepted exception). See the
  [capture audit](../tests/README.md#capture-order-and-checksum-residuals)
  for periodic residuals still rejected by this gate.
- Single shared health timer: per-segment silence / checksum-streak
  failsafe, TX release before relay drop, fault latch with reason,
  manual retry only.
- Restore-mode mix-up from v1.3.14 (remote_power/inserted defaults).
- Override temperature clamped 40-80C in the hub.
- TX-busy silent drops: counted and logged.
- Stale water/setpoint/burning values expire after 10s.
- Early emit at frame-complete time (latency trim, not elimination).
- Docs: 60C = BA33C (was B0341). Security provisioning notes in README.
- Host regression tests incl. real-capture replay (tests/README.md).

## Hardware still to solve
- Thermostat B-segment power in inserted mode (docs/HARDWARE-B-POWER.md).
- Receiver threshold: bus low level not 0V, PC817 LED does not turn off;
  zener + resistor change pending scope measurement of the low level.
- ESP32 hang with relays energised: external hardware watchdog in series
  with relay enable (software cannot cover a hung CPU).
- Security: per-device credentials require self-built firmware; the
  public prebuilt image cannot embed them. Device web page must not be
  tunnel-exposed without authentication.

## Must be validated on real hardware
- Bus low-level voltage and board supply source impedance (scope/load).
- Thermostat current draw; B feed + TX pull-down low level.
- Board tolerance of store-and-forward reply delay (~19ms late vs the
  original 6.66ms slot; docs/LATENCY.md). If intolerant, cut-through
  forwarding is required before inserted operation.
- TX waveform bit-exact vs genuine thermostat frames (logic analyzer).
- Remote off / override behaviour, relay drop on power loss, panel-off
  behaviour (no remote power-on in v1).
- 25us sampler stability under WiFi/display/HA load; RMT alternative.
- Aux-frame last-bit decoding discrepancy in capture replay.

Until the hardware items and real-device validations pass: bypass /
listen-only, auto_insert off, no automatic insertion.
