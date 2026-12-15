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

## Back-feed / interlock (added after independent review)
An isolated DC-DC does NOT prevent its output from back-feeding the
board supply: in bypass (relays released) the NC segment is connected
straight to the board bus, so an always-on B feed would parallel the
board 22V supply, drive reverse current into the board, and fight its
pull-down signalling. The earlier draft must not be built as drawn.
Required interlock, in order of preference:
1. Enable the DC-DC only while relays are energised: gate its enable
   (or input switch) from the same GPIO that drives the relays, with a
   hardware AND so a hung ESP32 with relays released cannot leave the
   feed on; add a series Schottky diode in the feed as a second barrier
   against reverse current (account for its drop in the voltage budget).
2. Sequencing: feed on only after relay contacts have transferred
   (delay ~50ms after energising), feed off before relays release on
   fault/manual exit, so the thermostat never sees both supplies and
   the board never sees the feed. Thermostat reboot on each transition
   must be observed on the bench (display restart, frame resumption
   time) and the insert window sized accordingly.
3. Light-load voltage: isolated DC-DC modules often rise well above
   nominal at light load; clamp with the TVS and verify B voltage at
   thermostat idle draw, not just under load.
4. Power-loss recovery: module supply loss drops relays to bypass and
   must also kill the feed (same 5V rail) so the original system is
   restored with no parallel source.
Switching transients on the bus during relay transfer (contact bounce,
thermostat input capacitance) must be scope-checked before inserted
operation.

## Status
Design proposal only, not a build instruction. No values are final
until the measurements above are taken. Hardware change required;
cannot be fixed in software.

## Relay contact reality vs GPIO command
GPIO state is a command, not proof of contact state: mechanical transfer
takes ~5-15ms, contacts bounce for ms, and a welded/stuck contact can
leave a segment connected (or disconnected) contrary to command. The
feed interlock must therefore not rely on GPIO alone: sequence with
delays exceeding worst-case transfer+bounce, keep the series diode as a
passive barrier, and treat contact welding as a credible fault (feed
could parallel the board supply, or thermostat could lose power while
firmware believes it is inserted). Detection options (B-segment voltage
sensing via isolated divider/ADC) are TBD. This remains a draft for
bench validation, not a construction plan.
