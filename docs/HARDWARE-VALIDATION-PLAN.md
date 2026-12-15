# Hardware validation plan (software freeze point, v1.4.0-dev)

Non-essential software feature work is frozen after this round. The
three blocking hardware questions, in order:

## 1. PC817 receiver threshold
- Measure bus low-level voltage (scope: probe wire1, ground clip wire2
  only, 5V/div, falling trigger ~15V, 1ms/div). Record idle voltage,
  low level, rise/fall times.
- Choose zener + series resistor per measured low level (table in chat
  history / REMEDIATION.md); modify both RX optocouplers (#1, #3).
- Verify: reconnect NC, STAT edges increment, DBG frames decode,
  water/setpoint values match panel.

## 2. B-segment thermostat power
- Measure board supply: open-circuit voltage, source impedance via
  known-load sag, thermostat current draw idle/transmitting.
- Bench-build isolated feed with interlock + series diode + TVS + PTC
  (docs/HARDWARE-B-POWER.md); verify no back-feed in bypass, B voltage
  at light load, TX pull-down low level matches original, thermostat
  reboot behaviour on transitions, contact bounce/weld fault handling.

## 3. Board reply-delay tolerance
- With 1+2 done, manual insert on the real boiler; logic analyzer on
  both segments: frame timing, board error/retry behaviour, panel
  display, over at least several minutes and a heating cycle.
- If intolerant: implement cut-through forwarding for unmodified
  frames before any further inserted operation.

## Parameters to record
Bus idle/low voltage, rise/fall, source impedance, thermostat draw,
B feed voltage idle/load, pull-down low level, insert transition
timing, board behaviour log. No formal insertion until all three pass.
