"""Pure decision logic of carla_control_publisher. Run: python3 -m pytest test_arbiter.py"""
import arbiter as a


def test_clamp_rejects_phantom_cipo_spike():
    assert a.clamp_accel(-50.0) == a.A_DES_MIN
    assert a.clamp_accel(-8.0) == -8.0
    assert a.clamp_accel(-2.5) == -2.5
    assert a.clamp_accel(9.0) == a.A_DES_MAX
    assert a.clamp_accel(0.0) == 0.0


def test_choose_source_prefers_fresh_safety_island_command():
    assert a.choose_source(10.0, None) == "vp"
    assert a.choose_source(10.0, 9.7) == "si"
    assert a.choose_source(10.0, 9.5) == "si"
    assert a.choose_source(10.0, 9.4) == "vp"


def run(steps, low=None):
    """Feed (source, vp_accel, speed) steps to hazard(); return on/off per step."""
    out = []
    for source, accel, speed in steps:
        low = a.hazard(source, accel, speed, low)
        out.append(low is not None)
    return out


def test_hazard_while_safety_island_drives():
    assert run([("si", 1.0, 12.0), ("si", 1.0, 0.0)]) == [True, True]


def test_no_hazard_for_an_fcw_level_brake():
    assert run([("vp", -4.9, 12.0)]) == [False]


def test_aeb_hazard_holds_through_the_creep_until_the_car_drives_off():
    # Twin highway, 2026-12-03: after the AEB VisionPilot asks for a little
    # acceleration while the car still rolls at 4 m/s. That is no drive-off.
    assert run([
        ("vp", -6.0, 16.6),   # AEB
        ("vp", 0.3, 13.5),    # slowing, VisionPilot asks to creep
        ("vp", 0.3, 4.0),
        ("vp", -1.0, 0.0),    # stopped
        ("vp", 1.0, 0.9),     # rolling off, under 1 m/s above the lowest
        ("vp", 1.0, 1.1),     # drives off
    ]) == [True, True, True, True, True, False]


def test_false_aeb_hazard_ends_when_the_car_speeds_up_again():
    assert run([("vp", -6.0, 12.0), ("vp", 0.2, 11.5), ("vp", 0.2, 12.6)]) == [True, True, False]


def test_hazard_after_safety_island_stop_holds_until_drive_off():
    assert run([("si", 0.0, 10.0), ("si", 0.0, 0.0), ("vp", 1.0, 0.5), ("vp", 1.0, 1.2)]) == [True, True, True, False]
