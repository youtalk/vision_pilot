"""The driver behind the steering wheel of the demo console, free of rclpy and carla.

A person turns a wheel on the console page. The turn does not go to the tires as it is.
VisionPilot's lateral controller is made for a car near the center of its lane: at
20 m/s it answers an offset of 1.2 m with the full lock (bench, 2026-12-04: the car left
the road 1 s after the hand let go). So this driver gives the car back only in the
center of a lane. Its modes:

- hand: the turn asks for a heading away from the lane, SLIDE_DEG at the full turn. So
  the car moves sideways at a steady rate, and at turn 0 it drives along the lane.
- settle: the hand let go. The car goes to the center of the nearest lane.
- vp: the car is in the center and drives along the lane, and VisionPilot's own angle is
  calm. VisionPilot steers again. Its estimate of the lane offset swings for about 3 s
  after the car entered a new lane (digital twin, 2026-12-04: a car that went back to
  VisionPilot in the center after 2.2 s was thrown 2.3 m to the side).

The driver never turns toward a car beside the ego. It does not leave the lanes: the
driving lanes of its direction, or only the lanes of DRIVER_LANES. It brings back a car
that is out of them. VisionPilot keeps the
speed in every mode. Angles are positive to the right.
"""
import math

FRESH_SEC = 0.5  # a wheel that sends no turn for this long is let go
LAT_ACCEL = 2.0  # m/s^2, the most that the driver adds to the lane's own curve
MAX_RAD = 0.1  # the tire angle at low speed
WHEELBASE_M = 2.85  # Lincoln MKZ
SLIDE_DEG = 4.0  # the heading from the lane at the full turn: 1.4 m/s sideways at 20 m/s
TAU_SEC = 0.5  # the heading follows the turn with this time constant
SETTLE_SEC = 1.5  # the settle aims at the center line this far ahead
# VisionPilot gets the car back this near the center line. In a curve, the settle and
# VisionPilot both drive about 0.3 m beside it.
DONE_M = 0.4
DONE_DEG = 1.0  # with this heading from the lane or less,
CALM_ACCEL = 1.0  # m/s^2: while its own angle asks for less than this beside the lane's curve
CALM_SEC = 1.0  # for this long (a swinging angle crosses that band in 0.2 s),
SETTLE_MAX_SEC = 10.0  # or after this time
# A car beside the ego: from this far behind its center to this far ahead, in the next lane.
BESIDE_BEHIND_M = 30.0
BESIDE_AHEAD_M = 12.0
BESIDE_NEAR_M = 1.0
BESIDE_FAR_M = 5.5
EDGE_M = 0.8  # with no lane on that side, the hand gets the car this far from the center line


def hand_turn(datagrams, now, last):
    """The newest turn of the wheel. datagrams: what arrived since the last call, as
    bytes: a number from -1 (full left) to 1 for a hand on the wheel, anything else
    (the page sends b"r") after it let go. last: the (turn, time) of the call before, or
    None. Returns the new (turn, time), or None while no hand is on the wheel."""
    for data in datagrams:
        try:
            turn = float(data)
        except ValueError:
            turn = math.nan
        last = (max(-1.0, min(1.0, turn)), now) if turn == turn else None
    return last if last is not None and now - last[1] <= FRESH_SEC else None


def calm(vp_angle, speed, kappa):
    """VisionPilot's own tire angle is near the angle of the lane's curve."""
    return abs(vp_angle - math.atan(WHEELBASE_M * kappa)) * max(speed, 1.0) ** 2 / WHEELBASE_M < CALM_ACCEL


def next_mode(mode, hand, settle_sec, offset_m, heading_deg, calm_sec):
    """hand: a hand is on the wheel. settle_sec: the time since it let go. calm_sec: for
    how long VisionPilot's angle is calm."""
    if hand:
        return "hand"
    if mode == "vp" or settle_sec > SETTLE_MAX_SEC:
        return "vp"
    done = abs(offset_m) < DONE_M and abs(heading_deg) < DONE_DEG and calm_sec >= CALM_SEC
    return "vp" if done else "settle"


def settle_turn(offset_m, speed):
    """The turn that brings the car to the center line. offset_m: the car is this far
    right of it."""
    aim = math.degrees(math.atan2(offset_m, max(speed, 5.0) * SETTLE_SEC))
    return max(-1.0, min(1.0, -aim / SLIDE_DEG))


def clear_turn(turn, others):
    """No turn toward a car beside the ego. others: (ahead, right) of each other car in
    meters, in the frame of the ego."""
    for ahead, right in others:
        if -BESIDE_BEHIND_M < ahead < BESIDE_AHEAD_M and BESIDE_NEAR_M < abs(right) < BESIDE_FAR_M and turn * right > 0:
            return 0.0
    return turn


def tire_angle(turn, speed, heading_deg, kappa):
    """heading_deg: the heading of the car less the heading of the lane. kappa: the
    curvature of the lane in 1/m. The result is the lane's own angle plus a part for the
    turn, which gives LAT_ACCEL at most, so a hand on a mouse cannot spin the car."""
    v = max(speed, 1.0)
    add = WHEELBASE_M / (v * TAU_SEC) * math.radians(turn * SLIDE_DEG - heading_deg)
    limit = min(MAX_RAD, LAT_ACCEL * WHEELBASE_M / v ** 2)
    return math.atan(WHEELBASE_M * kappa) + max(-limit, min(limit, add))


def edge_turn(turn, offset_m, room):
    """Less turn toward a side with no lane to go to, and none at EDGE_M from the center
    line: the car comes near the line of the road edge and does not cross it.
    room: (a lane is on the left, a lane is on the right)."""
    if turn < 0 and not room[0]:
        return max(turn, min(1.0, -1.0 - offset_m / EDGE_M))  # past EDGE_M: back toward the center
    if turn > 0 and not room[1]:
        return min(turn, max(-1.0, 1.0 - offset_m / EDGE_M))
    return turn


def steer(mode, turn, speed, offset_m, heading_deg, kappa, on_road, others, room=(True, True)):
    """The tire angle in mode hand or settle, and True if a car beside the ego holds the
    turn back. turn: of the hand, used in mode hand while the car is in a lane."""
    if mode != "hand" or not on_road:
        turn = settle_turn(offset_m, speed)
    else:
        turn = edge_turn(turn, offset_m, room)
    clear = clear_turn(turn, others)
    return tire_angle(clear, speed, heading_deg, kappa), clear != turn


def allowed_lanes(text):
    """DRIVER_LANES: the lane ids that the wheel can use, for example "-2,-3" on the
    highway, where the outer lanes are emergency lanes. Empty: every driving lane."""
    return {int(x) for x in text.split(",") if x.strip()}
