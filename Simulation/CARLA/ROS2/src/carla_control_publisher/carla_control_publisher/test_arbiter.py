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


def test_hazard_while_safety_island_drives():
    assert a.hazard("si", 1.0, False)
    assert a.hazard("si", 1.0, True)


def test_hazard_from_visionpilot_aeb_until_it_accelerates_again():
    assert not a.hazard("vp", -4.9, False)    # FCW-level brake: no hazard
    assert a.hazard("vp", -5.1, False)        # VisionPilot's AEB threshold
    assert a.hazard("vp", -2.0, True)         # easing off the brake: still on
    assert a.hazard("vp", 0.0, True)          # standing: still on
    assert not a.hazard("vp", 0.1, True)      # drives off: off


def test_hazard_after_safety_island_stop_holds_until_drive_off():
    assert a.hazard("vp", 0.0, a.hazard("si", 0.0, False))
