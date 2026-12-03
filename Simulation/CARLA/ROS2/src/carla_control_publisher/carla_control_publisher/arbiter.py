"""Decisions of carla_control_publisher, kept free of rclpy so they are testable.

VisionPilot's steering/throttle pair drives CARLA. When the Safety Island on
the X5H CR52 publishes a fresh control_cmd (bridged from domain 2 and
restamped on the board), that command wins: it is the stop ramp, and the
demo's claim is that the CR52 made that decision.
"""
A_DES_MIN = -8.0   # a phantom CIPO once produced -50 m/s^2
A_DES_MAX = 1.5
SI_FRESH_SEC = 0.5  # 3 CR52 control cycles at 0.15 s


def clamp_accel(a: float) -> float:
    return max(A_DES_MIN, min(A_DES_MAX, a))


def choose_source(now: float, si_rx_time):
    if si_rx_time is not None and now - si_rx_time <= SI_FRESH_SEC:
        return "si"
    return "vp"


AEB_ACCEL = -5.0  # VisionPilot flags AEB below this (safety_guardian planning.cpp)
DRIVE_OFF_MPS = 1.0  # adas-dashboard AebHold: 1 m/s above the lowest speed is a drive-off


def hazard(source: str, vp_accel: float, speed: float, low):
    """Hazard lights on the hero. low is the lowest speed since they came on,
    None while they are off, and the result is the new low. They come on while
    the Safety Island drives or at a VisionPilot AEB (vp_accel is its raw
    command, before clamp_accel). They stay on until the car drives off: its
    speed rises 1 m/s above the lowest since then. VisionPilot's own command
    cannot end them, because after an AEB it asks to creep while the car still
    rolls."""
    if source == "si" or vp_accel < AEB_ACCEL:
        return speed if low is None else min(low, speed)
    if low is None or speed > low + DRIVE_OFF_MPS:
        return None
    return min(low, speed)
