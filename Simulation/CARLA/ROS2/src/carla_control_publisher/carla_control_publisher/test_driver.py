"""The driver of the console's steering wheel. Run: python3 -m pytest test_driver.py"""
import math

import driver as d


def test_hand_turn_takes_the_newest_number_and_ends_when_the_wheel_is_silent():
    last = d.hand_turn([b"0.2", b"0.4"], 10.0, None)
    assert last == (0.4, 10.0)
    assert d.hand_turn([], 10.5, last) == last
    assert d.hand_turn([], 10.6, last) is None
    assert d.hand_turn([b"7"], 10.0, None) == (1.0, 10.0)


def test_hand_turn_ends_at_once_when_the_page_says_that_the_hand_let_go():
    assert d.hand_turn([b"0.3", b"r"], 10.0, None) is None
    assert d.hand_turn([b"r"], 10.1, (0.3, 10.0)) is None
    assert d.hand_turn([b"nan"], 10.1, (0.3, 10.0)) is None


def test_modes_hand_then_settle_then_visionpilot_in_the_center():
    assert d.next_mode("vp", False, 0.0, 0.0, 0.0, 9.0) == "vp"
    assert d.next_mode("vp", True, 0.0, 0.0, 0.0, 9.0) == "hand"
    assert d.next_mode("hand", False, 0.0, 1.2, 0.0, 9.0) == "settle"
    assert d.next_mode("settle", False, 2.0, 0.5, 0.1, 9.0) == "settle"   # not near enough
    assert d.next_mode("settle", False, 2.0, 0.1, 1.2, 9.0) == "settle"   # not along the lane
    assert d.next_mode("settle", False, 2.0, -0.3, 0.3, 0.9) == "settle"  # VisionPilot not calm for long enough
    assert d.next_mode("settle", False, 2.0, -0.3, 0.3, 1.0) == "vp"
    assert d.next_mode("settle", False, 10.1, 1.0, 0.0, 0.0) == "vp"      # the time limit
    assert d.next_mode("settle", True, 2.0, 1.0, 0.0, 9.0) == "hand"


def test_visionpilot_is_calm_near_the_angle_of_the_curve():
    curve = math.atan(d.WHEELBASE_M * 0.002)
    assert d.calm(0.002, 20.0, 0.0) and d.calm(curve + 0.002, 20.0, 0.002)
    assert not d.calm(0.05, 20.0, 0.0)       # the twin, 0.2 s after the car went back too early
    assert not d.calm(curve - 0.01, 20.0, 0.002)
    assert d.calm(0.015, 12.0, 0.0) and not d.calm(0.015, 20.0, 0.0)   # the same angle is harder at speed


def test_no_turn_toward_a_car_beside_the_ego():
    beside_left, far_ahead_left, oncoming = (-5.0, -3.85), (40.0, -3.85), (0.0, -20.0)
    assert d.clear_turn(-1.0, [beside_left]) == 0.0
    assert d.clear_turn(1.0, [beside_left]) == 1.0
    assert d.clear_turn(-1.0, [far_ahead_left, oncoming]) == -1.0
    assert d.clear_turn(-0.5, [(-25.0, -3.85)]) == 0.0   # it comes up from behind
    assert d.clear_turn(-0.5, [(30.0, 0.0)]) == -0.5     # the lead car in the ego lane


def test_the_turn_adds_two_meters_per_second_squared_at_most():
    for speed in (12.0, 20.0, 30.0):
        angle = d.tire_angle(1.0, speed, -30.0, 0.0)   # the car points far from where the turn asks
        assert abs(speed ** 2 * angle / d.WHEELBASE_M - d.LAT_ACCEL) < 1e-9
    assert d.tire_angle(1.0, 20.0, d.SLIDE_DEG, 0.0) == 0.0   # at the heading of the full turn
    assert d.tire_angle(1.0, 0.0, 0.0, 0.0) == d.MAX_RAD
    assert d.tire_angle(0.0, 20.0, 0.0, 0.002) == math.atan(d.WHEELBASE_M * 0.002)   # the curve alone


def simulate(mode, turn_at, seconds, offset=0.0, heading=0.0, speed=20.0, others=(), lane_m=3.85, lanes=(-1, 2)):
    """A kinematic car on a straight road at 10 Hz, with the command one tick late.
    offset is from the center of the start lane, right is positive. lanes: how many lanes
    exist to the left (negative) and to the right. Returns the list of (mode, offset, heading).
    In mode vp nobody steers here, so only the first vp entry of a run means something."""
    out, late, settle_t0 = [], 0.0, 0.0
    for i in range(int(seconds * 10)):
        t = i * 0.1
        turn = turn_at(t)
        lane = max(lanes[0], min(lanes[1], round(offset / lane_m)))  # the nearest lane
        on_road = lanes[0] - 0.5 < offset / lane_m < lanes[1] + 0.5
        off = offset - lane * lane_m
        was = mode
        mode = d.next_mode(mode, turn is not None, t - settle_t0, off, heading, 9.0)
        if mode == "settle" and was != "settle":
            settle_t0 = t
            mode = d.next_mode(mode, False, 0.0, off, heading, 9.0)
        room = (lane > lanes[0], lane < lanes[1])
        angle = 0.0 if mode == "vp" else d.steer(mode, turn or 0.0, speed, off, heading, 0.0, on_road, others, room)[0]
        heading += math.degrees(speed / d.WHEELBASE_M * math.tan(late)) * 0.1
        offset += speed * math.sin(math.radians(heading)) * 0.1
        late = angle
        out.append((mode, offset, heading))
    return out


def test_a_lane_change_by_hand_ends_in_the_center_of_the_next_lane():
    # Full left for 3 s, then the hand lets go half a metre short of the next center line.
    run = simulate("vp", lambda t: -1.0 if t < 3.0 else None, 12.0)
    assert max(abs(h) for _, _, h in run) < d.SLIDE_DEG + 1.0
    left = next(i for i, (m, _, _) in enumerate(run) if m == "settle")
    back = next(i for i, (m, _, _) in enumerate(run) if i > left and m == "vp")
    assert back / 10 < 8.0
    assert abs(run[back][1] + 3.85) < d.DONE_M and abs(run[back][2]) < d.DONE_DEG


def test_a_hand_that_lets_go_on_the_lane_line_gets_a_lane_center():
    run = simulate("hand", lambda t: None, 10.0, offset=-1.8, heading=0.0)
    _, offset, heading = next(r for r in run if r[0] == "vp")   # as VisionPilot gets the car back
    assert abs(offset) < d.DONE_M and abs(heading) < d.DONE_DEG


def test_a_hand_that_holds_the_full_turn_stays_in_the_last_lane():
    # One lane to the left only: the car goes to it and then stays EDGE_M beside its center line.
    run = simulate("vp", lambda t: -1.0, 20.0)
    assert min(o for _, o, _ in run) > -(3.85 + d.EDGE_M + 0.3)
    assert abs(run[-1][1] + 3.85 + d.EDGE_M) < 0.1


def test_edge_turn_only_limits_the_side_with_no_lane():
    assert d.edge_turn(1.0, 0.0, (True, False)) == 1.0
    assert d.edge_turn(1.0, d.EDGE_M / 2, (True, False)) == 0.5
    assert d.edge_turn(1.0, d.EDGE_M * 1.25, (True, False)) == -0.25   # past the limit: back
    assert d.edge_turn(-1.0, d.EDGE_M + 0.2, (True, False)) == -1.0
    assert d.edge_turn(-1.0, -d.EDGE_M, (False, True)) == 0.0
    assert d.edge_turn(1.0, 1.5, (True, True)) == 1.0


def test_a_car_out_of_the_lanes_comes_back():
    run = simulate("hand", lambda t: -1.0, 8.0, offset=-(1.5 * 3.85 + 0.5))
    assert run[-1][1] > -(3.85 + d.EDGE_M + 0.3)


def test_the_car_stays_in_its_lane_while_a_car_is_beside_it():
    run = simulate("vp", lambda t: -1.0, 5.0, others=[(-3.0, -3.85)])
    assert all(abs(o) < 0.05 for _, o, _ in run)


def test_steer_says_when_a_car_beside_holds_the_turn_back():
    assert d.steer("hand", -1.0, 20.0, 0.0, 0.0, 0.0, True, [(-3.0, -3.85)]) == (0.0, True)
    assert d.steer("hand", -1.0, 20.0, 0.0, 0.0, 0.0, True, [])[1] is False


def test_allowed_lanes_from_the_environment_text():
    assert d.allowed_lanes("-2,-3") == {-2, -3}
    assert d.allowed_lanes("") == set()
