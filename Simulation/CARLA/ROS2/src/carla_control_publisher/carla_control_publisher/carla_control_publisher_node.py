import math
import os
import socket

import carla
import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from autoware_control_msgs.msg import Control
from std_msgs.msg import Float64

from . import driver
from .arbiter import clamp_accel, choose_source, hazard

L = carla.VehicleLightState
BLINKERS = int(L.LeftBlinker) | int(L.RightBlinker)
BRAKE = int(L.Brake)
# ponytail: a plain threshold, tune it at the bench. While it holds 12 m/s on
# the booth lap, the Ackermann controller dithers between throttle and brake
# 0.01-0.05 every few ticks (2026-12-03), which would blink the brake lights.
# The Safety Island stop applies 0.2-1.0.
BRAKE_LIGHT_MIN = 0.1


class CarlaControlPublisher(Node):
    def __init__(self):
        super().__init__('carla_control_publisher')

        # VisionPilot reports +cte as "ego right of path" and emits the tyre angle
        # in that same sense, so a positive angle steers right. CARLA's native
        # ROS2 ackermann path uses the same convention rather than REP-103:
        # AckermannControlConversion.h assigns steering_angle straight to
        # AckermannControl.steer, AckermannController.cpp only rescales it by
        # VehicleMaxSteering, and python_api.md documents that field as
        # "Desired steer (rad). Positive value is to the right."
        # The two conventions already agree — negating here turns lane keeping
        # into positive feedback. Expose it for a differently-signed source.
        self.declare_parameter('steering_sign', 1.0)
        self.steering_sign = self.get_parameter('steering_sign').value

        self.steering_sub_ = self.create_subscription(Float64, '/vehicle/steering_cmd', self.steering_callback, 1)
        self.throttle_sub_ = self.create_subscription(Float64, '/vehicle/throttle_cmd', self.throttle_callback, 1)
        self.speed_sub_ = self.create_subscription(Float64, '/vehicle/speed', self.speed_callback, 1)
        self.si_sub_ = self.create_subscription(Control, '/control/trajectory_follower/control_cmd', self.si_callback, 1)
        self.ackerman_control_pub_ = self.create_publisher(AckermannDriveStamped, "/carla/hero/ackermann_control_cmd", 1)

        self.speed = 0.0
        self.v_ref = 30.0
        self.steering_angle_cmd = 0.0
        self.acceleration = 0.0
        self.si_rx_time = None
        self.si_cmd = None

        # The steering wheel of the demo console: a person steers, VisionPilot
        # keeps the speed (driver.py). The console server sends the turn of the
        # wheel as UDP datagrams to this port, and gets the mode of the driver
        # back. Only this host can send. The wheel needs the CARLA client of
        # the hero lights. A Safety Island stop wins over it.
        self.declare_parameter('driver_port', 8073)
        self.driver_hand = None  # (turn, receive time) while a hand is on the wheel
        self.driver_mode = "vp"
        self.driver_wait = False  # a car beside the ego holds the turn back
        self.driver_lanes = driver.allowed_lanes(os.environ.get("DRIVER_LANES", ""))
        self.driver_settle_t0 = 0.0
        self.driver_calm_t0 = 0.0  # VisionPilot's own angle is calm since then
        self.map = None
        self.driver_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.driver_sock.setblocking(False)
        try:
            self.driver_sock.bind(('127.0.0.1', self.get_parameter('driver_port').value))
        except OSError as e:
            self.get_logger().warning(f'no steering wheel input: {e}')

        # Publish only once BOTH a fresh steering and a fresh throttle have
        # arrived. Each planning cycle in VisionPilot emits one steering + one
        # throttle together, so this fires once per cycle, at the planner's own
        # rate, with no zero-order-hold delay.
        self.have_steering = False
        self.have_throttle = False

        # Failsafe watchdog: if upstream stalls, don't keep applying the last
        # (possibly full-lock) command forever. See note below.
        self.last_cmd_time = self.get_clock().now()

        # Hero lights: hazards from a Safety Island stop or a VisionPilot AEB
        # until the car drives off (arbiter.hazard), brake lights while CARLA
        # really brakes. CARLA lights neither by itself. The lights never hold
        # up a command: a CARLA error only logs, and set_light_state does not
        # wait.
        self.declare_parameter('host', 'localhost')
        self.declare_parameter('port', 2000)
        self.vp_accel = 0.0
        self.hazard_low = None  # lowest speed since the hazards came on, None = off
        self.hero = None
        self.light_bits = None
        try:
            client = carla.Client(self.get_parameter('host').value, self.get_parameter('port').value)
            client.set_timeout(2.0)
            self.world = client.get_world()
        except Exception as e:
            self.world = None
            self.get_logger().warning(f'no CARLA, hero lights off: {e}')

    def publish_control(self):
        v = max(0.0, self.speed + self.acceleration * 2.0)

        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'hero'
        driver_angle = self.driver_steer()
        cmd.drive.steering_angle = float(self.steering_angle_cmd if driver_angle is None else driver_angle)  # radians
        cmd.drive.steering_angle_velocity = 0.0
        cmd.drive.speed = v
        cmd.drive.acceleration = self.acceleration
        cmd.drive.jerk = 10.0
        self.ackerman_control_pub_.publish(cmd)

        # self.last_cmd_time = now

    def driver_read(self):
        """Take the wheel's datagrams. Returns the page to answer, or None."""
        datagrams, sender = [], None
        try:
            while True:
                data, sender = self.driver_sock.recvfrom(64)
                datagrams.append(data)
        except OSError:  # nothing more to read, or no socket
            pass
        now = self.get_clock().now().nanoseconds * 1e-9
        self.driver_hand = driver.hand_turn(datagrams, now, self.driver_hand)
        return sender

    def driver_steer(self):
        """The tire angle of the console's driver, or None while VisionPilot steers."""
        if self.driver_hand is None and self.driver_mode == "vp":
            return None
        if self.hero is None or self.map is None:
            self.driver_mode = "vp"
            return None
        try:
            return self.driver_angle(self.get_clock().now().nanoseconds * 1e-9)
        except Exception as e:  # any CARLA error: VisionPilot keeps the wheel
            self.driver_mode = "vp"
            self.get_logger().warning(f'steering wheel: {e}', throttle_duration_sec=10.0)
            return None

    def driver_angle(self, now):
        tf = self.hero.get_transform()
        loc = tf.location
        lane = self.map.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        on_road = self.map.get_waypoint(loc, project_to_road=False, lane_type=carla.LaneType.Driving) is not None
        # In a lane that the wheel cannot use, the car is off the road, and the
        # nearest lane that it can use is the one to go back to.
        for _ in range(3):
            if not self.driver_lanes or lane.lane_id in self.driver_lanes:
                break
            on_road = False
            toward = min(self.driver_lanes, key=lambda i: abs(i - lane.lane_id))
            # On one carriageway, a lane farther from the center of the road is to the right.
            side = lane.get_right_lane() if abs(toward) > abs(lane.lane_id) else lane.get_left_lane()
            if side is None:
                break
            lane = side
        def usable(side):  # a lane to go to: of this direction, and one that the wheel can use
            return (side is not None and side.lane_type == carla.LaneType.Driving
                    and side.lane_id * lane.lane_id > 0
                    and (not self.driver_lanes or side.lane_id in self.driver_lanes))
        room = (usable(lane.get_left_lane()), usable(lane.get_right_lane()))
        center, right = lane.transform.location, lane.transform.get_right_vector()
        offset = (loc.x - center.x) * right.x + (loc.y - center.y) * right.y

        def turned(yaw):  # degrees to the right of the lane, -180..180
            return (yaw - lane.transform.rotation.yaw + 180.0) % 360.0 - 180.0
        heading = turned(tf.rotation.yaw)
        ahead = lane.next(10.0)
        kappa = math.radians(turned(ahead[0].transform.rotation.yaw)) / 10.0 if ahead else 0.0

        hand = self.driver_hand is not None
        if not hand and self.driver_mode == "hand":
            self.driver_settle_t0 = now
        if self.driver_mode == "vp" or not driver.calm(self.steering_angle_cmd, self.speed, kappa):
            self.driver_calm_t0 = now
        self.driver_mode = driver.next_mode(self.driver_mode, hand, now - self.driver_settle_t0, offset, heading,
                                            now - self.driver_calm_t0)
        if self.driver_mode == "vp":
            return None
        fwd, rgt = tf.get_forward_vector(), tf.get_right_vector()
        others = []
        for actor in self.world.get_actors().filter('vehicle.*'):
            if actor.id != self.hero.id:
                o = actor.get_location()
                others.append(((o.x - loc.x) * fwd.x + (o.y - loc.y) * fwd.y,
                               (o.x - loc.x) * rgt.x + (o.y - loc.y) * rgt.y))
        angle, self.driver_wait = driver.steer(self.driver_mode, self.driver_hand[0] if hand else 0.0, self.speed,
                                               offset, heading, kappa, on_road, others, room)
        return angle

    def try_publish(self):
        if self.have_steering and self.have_throttle:
            now = self.get_clock().now().nanoseconds * 1e-9
            source = choose_source(now, self.si_rx_time)
            page = self.driver_read()
            if source == "vp":
                self.publish_control()
            else:
                self.driver_hand, self.driver_mode = None, "vp"  # the stop ends the hand's turn
            if page is not None:
                try:
                    wait = self.driver_wait and self.driver_mode == "hand"
                    self.driver_sock.sendto(b"wait" if wait else self.driver_mode.encode(), page)
                except OSError:
                    pass
            self.have_steering = False
            self.have_throttle = False
            self.update_lights(source)

    def update_lights(self, source):
        self.hazard_low = hazard(source, self.vp_accel, self.speed, self.hazard_low)
        if self.world is None:
            return
        try:
            if self.hero is None or not self.hero.is_alive:
                self.hero = next((a for a in self.world.get_actors().filter('vehicle.*')
                                  if a.attributes.get('role_name') == 'hero'), None)
                self.light_bits = None
                if self.hero is None:
                    return
                self.map = self.world.get_map()  # for the steering wheel
            # The brake of the last tick, from this client's snapshot: what the
            # Ackermann controller applied, not what was commanded.
            braking = self.hero.get_control().brake > BRAKE_LIGHT_MIN
            bits = (BLINKERS if self.hazard_low is not None else 0) | (BRAKE if braking else 0)
            if bits != self.light_bits:
                self.hero.set_light_state(L(bits))
                self.light_bits = bits
        except Exception as e:  # any CARLA error, so the command path never dies on a lamp
            self.get_logger().warning(f'hero lights: {e}', throttle_duration_sec=10.0)

    def steering_callback(self, msg):
        # self.get_logger().info(f'Steering command received: {msg.data}')
        self.steering_angle_cmd = self.steering_sign * msg.data
        self.have_steering = True
        self.try_publish()

    def throttle_callback(self, msg):
        # self.get_logger().info(f'Throttle command received: {msg.data}')
        self.vp_accel = msg.data
        self.acceleration = clamp_accel(msg.data)
        self.have_throttle = True
        self.try_publish()

    def speed_callback(self, msg):
        self.speed = msg.data

    def si_callback(self, msg):
        self.si_cmd = msg
        self.si_rx_time = self.get_clock().now().nanoseconds * 1e-9
        self.publish_si()
        self.update_lights("si")

    def publish_si(self):
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'hero'
        cmd.drive.steering_angle = self.steering_sign * float(self.si_cmd.lateral.steering_tire_angle)
        cmd.drive.speed = max(0.0, float(self.si_cmd.longitudinal.velocity))
        cmd.drive.acceleration = float(self.si_cmd.longitudinal.acceleration)
        cmd.drive.jerk = 10.0
        self.ackerman_control_pub_.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CarlaControlPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
