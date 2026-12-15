# Store-and-forward latency analysis

## Question
Does the time-grid sampling decoder fix the communication delay caused by
store-and-forward forwarding? **No.** Grid sampling fixes *decoding
correctness* (long same-level runs, trailing 0 merged into idle). It does
not change *when* a frame can be forwarded.

## Timing budget (measured protocol facts)
- Frame: sync 1000+1000us + 20 bits x 219.5us = 6.39ms.
- Cycle 200.26ms; thermostat frame starts ~6.66ms after board frame start,
  i.e. ~0.28ms after the board frame ends (logic-analyzer captures
  2.sr/3.sr, 2026-12-03/04).
- Store-and-forward, one direction: receive 6.39ms + completion wait +
  retransmit 6.39ms. With the original 4ms idle confirmation: ~16.8ms.
  With early emit at frame-complete time (v1.4.0-dev): ~12.8ms + loop
  scheduling delay (display redraw blocks the loop ~51ms once per 2s;
  sampler is timer-driven so edges are not lost, but emit/forward can be
  delayed by a redraw).

## Consequence
Timeline, t=0 at board frame start. Original: board frame ends 6.39ms,
thermostat reply starts 6.66ms, ends ~13.05ms. Store-and-forward: board
frame fully received 6.39ms, retransmission ends ~12.8ms; thermostat
then replies (assuming it answers 0.28ms after frame end, as captured),
reply fully received by the module ~19.5ms, retransmitted to the board
ending ~25.9ms. So the reply *start* at the board is ~19.5ms vs the
original 6.66ms slot: about 12.8ms late at start, 12.8ms late at end.
(Earlier draft mixed reply start/end points; this is the corrected
accounting.) Whether the board tolerates this (retry next 200ms cycle,
error state, or ignore) is **unknown and must be measured on the real
boiler**; no capture evidence establishes the tolerance window.

## Options if the board does not tolerate it
1. Cut-through forwarding for unmodified frames: mirror RX level to TX
   with ~1-bit delay. Board->thermostat is always verbatim, so this
   direction can be cut-through unconditionally. Thermostat->board can be
   cut-through when neither override nor remote-off is active.
2. Modified frames (override / remote-off) inherently need the setpoint
   decoded first; the earliest decision point is after Cmd+Data are
   received (~5.5ms into the frame), so a hybrid (cut-through sync/Cmd,
   then synthesize the tail) is possible but must be validated bit-exact
   against captures before use on a gas appliance.
3. RMT hardware TX/RX would reduce jitter and CPU dependence of the 25us
   sampler but does not by itself remove store-and-forward latency.

## Status
Software: early emit implemented. Hardware/real-device: board tolerance
window unmeasured; cut-through not implemented. Do not claim inserted
operation works until the bench test in docs/REMEDIATION.md passes.
