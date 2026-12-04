"""Passing and failing cases for every check on the synthetic fixture."""

from dataclasses import replace

import pytest
import synthetic as s
from cad_khana.mechanism.assertions import evaluate

from fixture_check import Fixture, Tolerance


def results(f: Fixture) -> dict[str, object]:
    return {r.name: r for r in evaluate(f.assembly())}


def failed(f: Fixture) -> set[str]:
    return {name for name, r in results(f).items() if not r.passed}


def value(f: Fixture, name: str) -> float:
    return results(f)[name].value


@pytest.fixture(scope="module")
def good():
    return results(s.fixture())


def test_good_fixture_all_green(good):
    failures = [name for name, r in good.items() if not r.passed]
    assert failures == []
    assert len(good) > 40  # not vacuously green


@pytest.mark.parametrize("name, expected", [
    ("F1:pads_in_contact", 3),
    ("F6:constrained_dof", 6),
    ("pin:Pin_B:cad_dia_clearance_mm", 0.032),
    ("pin:Pin_B:shoulder_gap_mm", 2.0),
    ("pin:Pin_B:worst_case_clearance_mm", 0.025),
    ("pin:Pin_C:diamond_relief_mm", 8.968 - 5.5),
    ("pin:Pin_C:diamond_orientation_error_deg", 0.0),
    ("flush:Block:+Z", 0.0),
    ("K8:floating_bodies", 0),
    ("F3:clamp_over_pad_mm:Clamp_Pad", 8.0),   # clamping center on pad center, pad Ø16
])
def test_measured_values(good, name, expected):
    assert good[name].value == pytest.approx(expected, abs=2e-3)


def test_support_triangle_and_stability(good):
    # A1(-40,-30) A2(40,-30) A3(0,40): shortest altitude is to edge A1-A3
    assert good["F1:support_triangle_min_height_mm"].value == pytest.approx(80 * 70 / (80.6226), abs=0.01)
    assert good["warn:F2:stability_margin_mm"].value > 0


def test_reversed_diamond_fails():
    g = s.bodies()
    g["Pin_C"] = s.diamond_pin(narrow="Y")
    f = failed(s.fixture(g))
    assert "pin:Pin_C:diamond_relief_mm" in f
    assert "pin:Pin_C:diamond_orientation_error_deg" in f


def test_cylindrical_pin_declared_as_diamond_fails():
    g = s.bodies()
    g["Pin_C"] = s.round_pin(30, 0)
    f = failed(s.fixture(g))
    assert "pin:Pin_C:diamond_relief_mm" in f


def test_two_round_pins_overconstrained():
    f = s.fixture()
    pins = tuple(replace(p, diamond=False) for p in f._pins)
    f = replace(f, _pins=pins)
    assert value(f, "F6:constrained_dof") == 7
    assert "F6:constrained_dof" in failed(f)


def test_missing_pad_contact():
    g = s.bodies()
    g["Pad_A3"] = s.move(g["Pad_A3"], z=-0.5)   # pad 0.5 mm short
    f = failed(s.fixture(g))
    assert "F1:pads_in_contact" in f
    assert "contact:Pad_A3" in f


def test_tight_pin_fails_worst_case():
    f = s.fixture()
    pins = tuple(replace(p, pin=Tolerance.iso(9.0, "js6")) if p.name == "Pin_B" else p for p in f._pins)
    fail = failed(replace(f, _pins=pins))
    assert "pin:Pin_B:worst_case_clearance_mm" in fail


def test_clamp_off_pad():
    g = s.bodies()
    g["Clamp_Pad"] = s.move(g["Clamp_Pad"], x=12)
    assert "F3:clamp_over_pad_mm:Clamp_Pad" in failed(s.fixture(g))


def test_gap_and_flush():
    g = s.bodies()
    g["Block"] = s.move(g["Block"], x=-1, z=0.5)
    f = failed(s.fixture(g))
    assert "gap:Block" in f
    assert "flush:Block:+Z" in f


def test_removal_path_obstruction():
    g = s.bodies()
    g["Obstacle"] = s._box(-10, 10, -10, 10, 50, 55) + s._box(-10, 10, 70, 80, 20, 55)  # bridge attached to base
    f = failed(s.fixture(g))
    assert "clear_of:removal_path:30mm>=0" in f
    assert "K8:floating_bodies" not in f


def test_floating_body_and_acceptance():
    g = s.bodies()
    g["Floating"] = s._box(80, 90, 80, 90, 30, 40)
    f = s.fixture(g)
    assert "K8:floating_bodies" in failed(f)
    f2 = f.accept_floating("Floating", "test")
    res = results(f2)
    assert res["K8:floating_bodies"].passed
    assert res["warn:K8:accepted_floating:Floating"].value == 1


def test_known_interference():
    g = s.bodies()
    g["Extra"] = s._box(60, 70, 60, 70, 15, 30)  # embedded 5 mm into the base
    f = s.fixture(g)
    assert any(name.startswith("no_interference:") for name in failed(f))
    f2 = f.known_interference("Base", "Extra", "test")
    assert not any(name.startswith("no_interference:") for name in failed(f2))
    assert results(f2)["known_interference:Base/Extra"].passed


def test_invalid_declarations():
    f = Fixture.from_bodies(s.bodies(), part="Part")
    with pytest.raises(KeyError):
        f.datum_a(["Pad_A1", "Pad_X", "Pad_A3"])
    with pytest.raises(KeyError):
        f.moving("Missing_*")
    with pytest.raises(KeyError):
        Fixture.from_bodies(s.bodies(), part="Missing")
    with pytest.raises(ValueError):
        f.datum_a(list(s.PADS)).clamp("Pad_A1").assembly()   # pad declared as both datum and clamp
    with pytest.raises(ValueError):
        f.go_nogo_gauge("Pin_B", direction=(0, 0, 1), stroke=1, go_dia=1, modifier="LMC")


def test_immutability():
    f = Fixture.from_bodies(s.bodies(), part="Part")
    f2 = f.datum_a(list(s.PADS))
    assert f._datum is None and f2._datum is not None
    with pytest.raises(KeyError):
        f.add_body("Base", s._box(0, 1, 0, 1, 0, 1))


# --- "False green" scenarios from Gemini's final review -------------------------------------

def test_shoulder_touching_part_fails():
    g = s.bodies()
    g["Pin_B"] = s._cylinder(-30, 0, 20, 40, 8) + s._cylinder(-30, 0, 40, 46, s.PIN_DIA / 2)
    g["Pad_A1"] = g["Pad_A1"]  # pads unchanged
    f = failed(s.fixture(g))
    assert "pin:Pin_B:shoulder_gap_mm" in f


def test_flush_does_not_match_opposite_face():
    g = s.bodies()
    g["Block"] = s._box(63, 80, -20, 20, 20, 40)   # top Z=40 = plane of the part's BOTTOM face
    assert "flush:Block:+Z" in failed(s.fixture(g))


def test_three_diamond_pins_layout_fails():
    g = s.bodies()
    g["Pin_D"] = s.diamond_pin(0, -20)
    g["Part"] = g["Part"] - s._cylinder(0, -20, 39, 43, 4.5)
    f = s.fixture(g).diamond_pin("Pin_D", hole=s.HOLE, pin=s.PIN)
    f = replace(f, _pins=tuple(replace(p, diamond=True) for p in f._pins))
    assert "F6:pin_layout" in failed(f)


def test_duplicate_pin_raises():
    with pytest.raises(ValueError):
        s.fixture().round_pin("Pin_B").assembly()


def test_offset_pin_fails_worst_case_clearance():
    g = s.bodies()
    g["Pin_B"] = s.round_pin(-30 + 0.015, 0)   # no interference in CAD (radial clearance 0.016)
    f = failed(s.fixture(g))
    assert "pin:Pin_B:worst_case_clearance_with_offset_mm" in f
    assert not any(a.startswith("no_interference:") for a in f)


def test_diamond_pin_declared_as_round_fails():
    f = s.fixture()
    f = replace(f, _pins=tuple(replace(p, diamond=False) if p.name == "Pin_C" else p for p in f._pins))
    assert "pin:Pin_C:roundness" in failed(f)


def test_slot_perpendicular_to_bc_fails():
    from build123d import Pos, Rot, SlotCenterToCenter, extrude
    g = s.bodies()
    p = s._box(-60, 60, -50, 50, 40, 42) - s._cylinder(-30, 0, 39, 43, 4.5)
    p -= Pos(30, 0, 39) * Rot(0, 0, 90) * extrude(SlotCenterToCenter(3.0, 9.0), 4)
    g["Part"] = p
    assert "pin:Pin_C:slot_orientation_error_deg" in failed(s.fixture(g))


def test_inverted_gravity_unstable():
    f = replace(s.fixture(), gravity=(0, 0, 1), strict_stability=True)
    assert "F2:stability_margin_mm" in failed(f)


def test_clamp_pressing_overhanging_flange_fails():
    g = s.bodies()
    # add a tab 20 mm above A1 (air gap underneath) and clamp onto it
    g["Part"] = g["Part"] + s._box(-50, -30, -40, -20, 60, 62) + s._box(-60, -58, -40, -20, 42, 62)
    g["Clamp_Pad"] = s._cylinder(-40, -30, 62, 72, 6)
    g["Clamp_Arm"] = s._box(-45, -35, -65, -25, 72, 77)
    g["Clamp_Post"] = s._box(-45, -35, -65, -55, 20, 72)
    f = failed(s.fixture(g))
    assert "F3:clamp_column_filled:Clamp_Pad" in f


def test_gauge_missing_hole_fails():
    g = s.bodies()
    # Ø6 hole in a vertical side wall (2 mm flange on part edge) and Ø4 GO gauge along X
    g["Part"] = g["Part"] + s._box(-60, -58, -10, 10, 42, 60)
    from build123d import Pos, Rot
    g["Part"] = g["Part"] - Pos(-59, 0, 52) * Rot(0, 90, 0) * s.Cylinder(3, 4)
    gauge = Pos(-75, 0, 52) * Rot(0, 90, 0) * s.Cylinder(2, 20)
    shifted = Pos(-75, 2, 52) * Rot(0, 90, 0) * s.Cylinder(2, 20)
    for body, should_fail in ((gauge, False), (shifted, True)):
        g["GO"] = body
        f = s.fixture(g).go_nogo_gauge("GO", direction=(1, 0, 0), stroke=10, go_dia=4.0)
        fail = failed(f)
        hits = {a for a in fail if a.startswith("gauge:GO")}
        assert bool(hits) == should_fail, fail


# --- K9: clamp opening arc ------------------------------------------------------------------

def _opening_clamp(g):
    f = s.fixture(g)
    c = replace(f._clamps[0], group=None, arm=("Clamp_Arm",), pivot=((-40, -65, 57), (1, 0, 0)), opening=90.0)
    return replace(f, _clamps=(c,))


def test_clamp_opening_clear():
    assert value(_opening_clamp(s.bodies()), "K9:clamp_opening_deg:Clamp_Pad") == 90


def test_clamp_opening_obstructed():
    g = s.bodies()
    g["Ceiling"] = s._box(-50, -30, -35, -25, 75, 80)   # above the arm tip's opening arc
    f = _opening_clamp(g)
    r = results(f)["K9:clamp_opening_deg:Clamp_Pad"]
    assert not r.passed
    assert 20 < r.value < 35   # analytical: arm tip hits the ceiling at ~27°


def test_clamp_opening_rotates_group_too():
    g = s.bodies()
    g["Ceiling"] = s._box(-50, -30, -35, -25, 75, 80)
    f = s.fixture(g)
    c = replace(f._clamps[0], group="Clamp_Arm", arm=(), pivot=((-40, -65, 57), (1, 0, 0)), opening=90.0)
    assert "K9:clamp_opening_deg:Clamp_Pad" in failed(replace(f, _clamps=(c,)))


def test_clamp_pivot_without_arm_raises_and_skipped_warning():
    f = Fixture.from_bodies(s.bodies(), part="Part")
    with pytest.raises(ValueError):
        f.clamp("Clamp_Pad", pivot=((0, 0, 0), (1, 0, 0)))
    assert "warn:K9:skipped:Clamp_Pad" in results(s.fixture())


def _filleted_part():
    """Synthetic part plus a boss with a filleted rim: the fillet is a torus face, so no exact sweep exists."""
    from build123d import Axis, fillet
    boss = s._cylinder(0, -10, 42, 47, 5)
    boss = fillet(boss.edges().sort_by(Axis.Z)[-1], 1.0)
    return s.part() + boss


def test_removal_path_falls_back_to_sampling_on_torus_faces():
    g = s.bodies()
    g["Part"] = _filleted_part()
    r = results(s.fixture(g))
    assert r["warn:removal_path:30mm:sampled_step_mm"].value == pytest.approx(1.0)
    assert r["clear_of:removal_path:30mm>=0"].passed


def test_sampled_removal_path_still_finds_obstruction():
    g = s.bodies()
    g["Part"] = _filleted_part()
    g["Obstacle"] = s._box(-10, 10, -15, 80, 60, 65) + s._box(-10, 10, 70, 80, 20, 65)  # bridge over the boss
    assert "clear_of:removal_path:30mm>=0" in failed(s.fixture(g))


def test_pin_play_at_mmc_and_limit():
    r = results(s.fixture())
    assert r["warn:pin:Pin_B:pin_play_at_mmc_mm"].value == pytest.approx(9.0 - 8.960)
    fx = s.fixture()
    fx = replace(fx, _pins=tuple(replace(p, max_pin_play=0.02) if p.name == "Pin_B" else p for p in fx._pins))
    assert "pin:Pin_B:pin_play_at_mmc_mm" in failed(fx)


def test_rfs_datum_reference_warns():
    fx = s.fixture()
    fx = replace(fx, _pins=tuple(replace(p, datum_ref="RFS") if p.name == "Pin_B" else p for p in fx._pins))
    r = results(fx)
    assert r["warn:pin:Pin_B:rfs_datum_fixed_pin_shift_mm"].value == pytest.approx(9.10 - 8.960)
    with pytest.raises(ValueError):
        s.fixture().round_pin("Pin_B", hole=s.HOLE, pin=s.PIN, datum_ref="LMC")


def test_removal_exit_catches_overhead_obstacle():
    g = s.bodies()
    # bridge 40 mm above the part: beyond the 30 mm removal distance, but still in the way out
    g["Overhead"] = s._box(-10, 10, -10, 80, 85, 90) + s._box(-10, 10, 70, 80, 20, 90)
    f = failed(s.fixture(g))
    assert "clear_of:removal_path:30mm>=0" not in f
    assert "clear_of:removal_exit>=0" in f



def _stepped_gauge_fixture(stroke, nogo_end="stepped"):
    """Ø6 hole in a side flange (X -60..-58); gauge along +X: GO Ø4 at X -80..-67, NO-GO Ø6.5 step behind it."""
    from build123d import Pos, Rot
    g = s.bodies()
    g["Part"] = g["Part"] + s._box(-60, -58, -10, 10, 42, 60)
    g["Part"] = g["Part"] - Pos(-59, 0, 52) * Rot(0, 90, 0) * s.Cylinder(3, 4)
    g["GO"] = (Pos(-73.5, 0, 52) * Rot(0, 90, 0) * s.Cylinder(2, 13)
               + Pos(-85, 0, 52) * Rot(0, 90, 0) * s.Cylinder(3.25, 10))
    return s.fixture(g).go_nogo_gauge("GO", direction=(1, 0, 0), stroke=stroke, go_dia=4.0, nogo_dia=6.5,
                                      nogo_end=nogo_end)


def test_stepped_nogo_must_reach_the_hole():
    r = results(_stepped_gauge_fixture(10))
    x = r["gauge:GO:nogo_reaches_hole_mm"]
    assert not x.passed and x.value == pytest.approx(10.0, abs=0.01)
    r = results(_stepped_gauge_fixture(19.5))
    assert r["gauge:GO:nogo_reaches_hole_mm"].passed
    assert r["gauge:GO:nogo_reaches_hole_mm"].value == pytest.approx(0.5, abs=0.01)


def test_reversed_nogo_is_a_warn_record():
    r = results(_stepped_gauge_fixture(10, "reversed"))
    assert "gauge:GO:nogo_reaches_hole_mm" not in r
    assert "warn:gauge:GO:nogo_reversed" in r
    with pytest.raises(ValueError):
        _stepped_gauge_fixture(10, "sideways")


# --- coaxial outer cylinders must not be taken for the hole (FTC-10: lug arc around a datum hole) ------

def _bossed_part():
    """Synthetic part with a Ø20 boss on top around the Ø9 datum B hole: its outer face is coaxial with the hole."""
    return s.part() + s._cylinder(-30, 0, 42, 48, 10) - s._cylinder(-30, 0, 39, 49, 4.5)


def test_coaxial_boss_is_not_the_hole():
    g = s.bodies()
    g["Part"] = _bossed_part()
    g["Pin_B"] = s._cylinder(-30, 0, 20, 38, 8) + s._cylinder(-30, 0, 38, 50, s.PIN_DIA / 2)
    r = results(s.fixture(g))
    assert r["pin:Pin_B:cad_dia_clearance_mm"].value == pytest.approx(0.032, abs=1e-3)
    assert r["pin:Pin_B:shoulder_gap_mm"].value == pytest.approx(2.0, abs=1e-3)


def test_shoulder_touching_part_fails_next_to_a_boss():
    g = s.bodies()
    g["Part"] = _bossed_part()
    g["Pin_B"] = s._cylinder(-30, 0, 20, 40, 8) + s._cylinder(-30, 0, 40, 50, s.PIN_DIA / 2)
    assert "pin:Pin_B:shoulder_gap_mm" in failed(s.fixture(g))


def test_gauge_measures_the_bore_not_a_coaxial_boss():
    from build123d import Pos, Rot
    g = s.bodies()
    g["Part"] = (g["Part"] + s._box(-60, -58, -10, 10, 42, 60)
                 + Pos(-61, 0, 52) * Rot(0, 90, 0) * s.Cylinder(5, 2))           # Ø10 boss X -62..-60
    g["Part"] = g["Part"] - Pos(-60, 0, 52) * Rot(0, 90, 0) * s.Cylinder(3, 6)   # Ø6 bore through both
    g["GO"] = Pos(-76, 0, 52) * Rot(0, 90, 0) * s.Cylinder(2, 20)
    r = results(s.fixture(g).go_nogo_gauge("GO", direction=(1, 0, 0), stroke=10, go_dia=4.0))
    x = r["gauge:GO:go_covers_hole_mm"]
    assert "Ø6.000" in x.detail and "-62.00..-58.00" in x.detail, x.detail
