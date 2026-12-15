# Thermostat (B segment) power remediation

## Problem
The NR-15S thermostat is powered from the two-wire bus. With both relays
energised the thermostat segment (B) is fully disconnected from the board
segment (A); the existing board has only PC817 RX/TX on B, so the
thermostat loses power in inserted mode. This blocks inserted operation.

## Constraints
- Do not connect a plain 22V supply to B unverified: the board-side
  supply characteristics (open-circuit voltage, source impedance /
  short-circuit current, low-level voltage under pull-down) are not yet
  measured. The bus low level is suspected to be several volts, not 0V
  (2026-12-14 bench: receiver LED never turned off).
- Isolation between A and B and between bus and ESP32 ground must be
  preserved; module GND must never touch either bus wire.
- Fail-safe: module power loss must return to relay bypass (already the
  case) and the B supply must not back-feed the board segment.

## Proposed minimal-rework modification (existing soldered board)
Add a small isolated DC-DC module (e.g. B0524S-1W class, 5V in / 24V out,
1.5kV isolation) powered from the module 5V rail, output feeding B
through:
1. a series resistor chosen to mimic the measured board source impedance
   (value TBD after measurement; start from measured short-circuit
   current, limit B short-circuit current to that order);
2. a TVS clamp across B at ~27-30V for transients;
3. a fuse/PTC in series with the feed;
4. polarity: isolated output + via resistor to B wire1 (NC1 side),
   output - to B wire2 (NC2 side).
The existing PC817 TX pull-down on B must be able to pull B low against
this feed: verify pull-down current and resulting low level match the
original bus low level (scope measurement), otherwise adjust the series
resistor / TX drive. The RX threshold fix (zener in LED branch) is
separate and still required.

## Measurements required before choosing values
1. Bus idle voltage (known ~22V) and low-level voltage (scope, pending).
2. Board supply source impedance: load bus with known resistors, record
   voltage sag; or measure short-circuit current briefly via current
   meter (only if judged safe for the board; resistor method preferred).
3. Thermostat current draw in idle and during its frame transmission.
4. B-segment low level with the new feed + TX pull-down active.

## Alternatives considered
- Powering B from A through a resistor/diode bridge across the relays:
  breaks isolation between segments and couples faults; rejected.
- Battery/ supercap hold-up on B: thermostat draw unknown, inserted
  operation is continuous; rejected.
- Leaving thermostat on A and only intercepting one wire: breaks the
  two-wire signalling; rejected.

## Status
Design proposal only. No values are final until the measurements above
are taken. Hardware change required; cannot be fixed in software.
