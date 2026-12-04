# Changelog

## 0.2.0 (2026-12-04)

Tested against real parts from the NIST MBE PMI test models (FTC-06, FTC-08, FTC-09). Each one showed a gap in the
checks, and each gap is now covered.

Added
- Planar datums: `datum_b` (two rest buttons), `datum_c` (one button), pushers with `clamp(..., against="B"|"C")`.
  F6 accepts one 2-DOF locator (round pin or B face) and one 1-DOF locator (diamond pin or C face).
- Centre-plane datums: `datum_b/datum_c(center_plane=True, width=, max_shift=)` reports how far the centre plane of a
  width moves on fixed buttons.
- `removal(..., exit=True)`: the part has to travel past every fixture body, not only the declared distance.
- K10: removal treats clamps in their open position (swung by `opening` or pulled back by `retract`) as obstacles.
- `clamp(retract=, retract_direction=)`: straight pull-back clamps and pushers, path checked (K9).
- `go_nogo_gauge(nogo_end="stepped"|"reversed", nogo_reach=)`: a stepped NO-GO has to reach the hole mouth.
- Pins: `pin_play_at_mmc_mm` with `max_pin_play`, and `datum_ref="RFS"` warns about the shift a fixed pin allows.
- Example: fixture for NIST FTC-08 (machined tray), with two fault variants.
- GitHub Actions CI.

Changed
- Removal and gauge paths fall back to stepped copies (`path_step`) when the part has torus or freeform faces, with a
  `warn:` record. Before, they crashed.
- Bracket example: three clamps, the rear ones from the sides.
- Both examples mark their double-ended gauges `nogo_end="reversed"`: the NO-GO end sits behind the stop collar and
  never reaches the hole through the bushing.

## 0.1.0 (2026-11-23)

First release.
