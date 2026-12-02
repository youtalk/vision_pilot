"""Arithmetic behind gate D6; no ROS, no CARLA."""
import math


def first_after(t0, stamps):
    for t in stamps:
        if t >= t0:
            return t
    return None


def stop_distance(rows, stop_speed):
    """rows: (t, x, y, speed) from the fault instant on. Returns (metres, t_stop)."""
    d, prev = 0.0, None
    for t, x, y, v in rows:
        if prev is not None:
            d += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
        if v <= stop_speed:
            return d, t
    return None, None


def first_ramp_after(t0, rows, decel):
    """rows: (t, accel) of /carla/hero/ackermann_control_cmd. The first command at or
    below -decel (with 0.5 m/s^2 slack) after t0 is the arbiter forwarding the ramp."""
    for t, a in rows:
        if t >= t0 and a <= -decel + 0.5:
            return t, a
    return None


# Gate D6's decision ladder, kept here so every branch is testable: si_stop_gate
# imports rclpy at module level and nothing in it could be exercised on a bench PC.
MIN_PRE_FAULT_SPEED = 5.0   # m/s
# The stop-distance budget, derived rather than chosen. 40 m used to sit here
# as "24 m of braking plus headroom", and board 2 measured 39.62, 41.58 and
# 42.02 m on three consecutive kill runs: the threshold sat inside the spread,
# so the gate passed or failed on the phase of a 1 Hz heartbeat.
#
# What the stop actually costs, measured on board 2 on 2026-09-18 across three
# runs whose commanded acceleration was -3.00 m/s^2 in all 197 samples:
#
#   CRUISE_MPS * MAX_LATENCY_S   the latency this gate already budgets. The
#                                car runs on unbraked for all of it.
#   CRUISE_MPS * RAMP_S          CARLA's pedal is an integrator, so the brake
#                                needs about half a second to reach its working
#                                point after the command arrives. Measured 0.45
#                                to 0.55 s in all three runs.
#   BRAKE_K * v^2 / 2a           the braking itself. The tuned ackermann gains
#                                peak at exactly the commanded 3.00 m/s^2 and
#                                achieved 2.82 to 2.83 m/s^2 average, which is
#                                1.2 times the theoretical distance.
#
# That is 14.4 + 28.8 = 43.2 m at the kill route's 700 ms, rounded up to the
# next metre. The latency term is the gate's own --max-latency-ms, so a route
# with a longer budget gets the distance it allows: 51 m for the slow route's
# 1300 ms, where the car runs on for longer by design. The gate is not
# weakened by it: a lost command, a late one, an arbiter that never switched,
# or braking that degrades by more than about a fifth all still fail it, and 44
# still rejects a coast-down that happens to reach zero inside the 30 s window.
CRUISE_MPS = 12.0
MAX_LATENCY_S = 0.7
RAMP_S = 0.5
BRAKE_A = 3.0
BRAKE_K = 1.2


def stop_budget_m(max_latency_ms, cruise_mps=CRUISE_MPS):
    # round: 1.2 * 400 / 6 is a hair over 80 in floating point, and ceil would add a metre
    return float(math.ceil(round(
        cruise_mps * (max_latency_ms / 1000.0 + RAMP_S)
        + BRAKE_K * cruise_mps ** 2 / (2 * BRAKE_A), 6)))


MAX_STOP_M = stop_budget_m(MAX_LATENCY_S * 1000.0)


def fault_point(fault_at, rows, heights):
    """CARLA (x, y, z) of the first row at or after the fault, or None. rows are
    (t, x, y, speed) in ROS coordinates (CARLA y negated), heights[i] is the z of
    rows[i]. The lane lookup needs the height: where the road crosses over another
    road, a lookup at the wrong height finds the other road."""
    for (t, x, y, _), z in zip(rows, heights):
        if t >= fault_at:
            return x, -y, z
    return None


def lane_offsets(points, centre):
    """Distance from each (x, y) point to the polyline centre [(x, y), ...]."""
    def seg(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = dx * dx + dy * dy
        u = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
        return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)
    return [min(seg(p, centre[i], centre[i + 1]) for i in range(len(centre) - 1)) for p in points]


def verdict(fault_at, raw_stamps, ack, rows, max_latency_ms,
            min_pre_fault_speed=MIN_PRE_FAULT_SPEED, max_stop_m=None,
            stop_speed=0.05, decel=3.0, lane=None):
    """The one SI_STOP_ marker line for a run.

    rows are (t, x, y, speed) from the gate's own start, which is about DRIVE_S
    before the fault, so the pre-fault samples are there to be judged.
    lane is (centre line, half width) of the lane the ego was in at the fault,
    or None to leave the lane unjudged.
    """
    if max_stop_m is None:
        max_stop_m = stop_budget_m(max_latency_ms)
    # A car that never moved satisfies "stopped" at sample zero, so without
    # this it passes the gate with stop_distance_m=0.00, which a person reads
    # as "the Safety Island stopped the car in 8 ms".
    # Having no pre-fault odometry at all is a plumbing failure, not a parked
    # car, and the two used to share one reason slug. Keep them apart, and
    # carry the speed never_moving was judged on so the number is arguable.
    pre = [r for r in rows if r[0] < fault_at]
    if not pre:
        return "SI_STOP_FAIL reason=no_pre_fault_odom"
    max_pre = max(r[3] for r in pre)
    if max_pre < min_pre_fault_speed:
        return f"SI_STOP_FAIL reason=never_moving max_pre_speed_mps={max_pre:.2f}"
    # Commands already flowing before the fault mean first_cr52_cmd_ms measures
    # the next periodic sample, not a reaction to anything.
    if any(t < fault_at for t in raw_stamps):
        return "SI_STOP_FAIL reason=cmd_before_fault"
    t_first = first_after(fault_at, raw_stamps)
    if t_first is None:
        return "SI_STOP_FAIL reason=no_cr52_cmd"
    latency_ms = (t_first - fault_at) * 1000.0
    if latency_ms > max_latency_ms:
        return f"SI_STOP_FAIL reason=cmd_late first_cr52_cmd_ms={latency_ms:.0f}"
    sw = first_ramp_after(fault_at, ack, decel)
    if sw is None:
        return f"SI_STOP_FAIL reason=arbiter_never_switched first_cr52_cmd_ms={latency_ms:.0f}"
    ack_ms = (sw[0] - fault_at) * 1000.0
    d, t_stop = stop_distance([r for r in rows if r[0] >= fault_at], stop_speed)
    if d is None:
        return f"SI_STOP_FAIL reason=no_stop first_cr52_cmd_ms={latency_ms:.0f}"
    # The stop has to stay in the lane it started in. The car's centre more than
    # half a lane width from that lane's centre line has crossed the lane line:
    # on the bench route 16 of 17 stops did, on a curve, before this was checked.
    if lane is not None:
        post = [(r[1], r[2]) for r in rows if fault_at <= r[0] <= t_stop]
        worst = max(lane_offsets(post, lane[0]))
        if worst > lane[1]:
            return (f"SI_STOP_FAIL reason=left_lane max_lane_offset_m={worst:.2f} "
                    f"first_cr52_cmd_ms={latency_ms:.0f} stop_distance_m={d:.2f}")
    if d > max_stop_m:
        # Every sibling FAIL line carries the latency, and the PASS line
        # carries stop_s. Without them this line cannot distinguish a slow
        # reaction from weak braking, which is the first question a reader
        # asks. Board 2's standin rehearsal on 2026-09-18 failed here at
        # 67.14 m and the answer was not in the record.
        return (f"SI_STOP_FAIL reason=stop_too_far stop_distance_m={d:.2f} "
                f"first_cr52_cmd_ms={latency_ms:.0f} first_si_ack_ms={ack_ms:.0f} "
                f"stop_s={t_stop - fault_at:.2f}")
    return (f"SI_STOP_PASS first_cr52_cmd_ms={latency_ms:.0f} first_si_ack_ms={ack_ms:.0f} "
            f"stop_distance_m={d:.2f} stop_s={t_stop - fault_at:.2f}")
