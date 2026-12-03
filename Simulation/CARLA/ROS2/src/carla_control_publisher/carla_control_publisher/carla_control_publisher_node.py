import carla
import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from autoware_control_msgs.msg import Control
from std_msgs.msg import Float64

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
        cmd.drive.steering_angle = float(self.steering_angle_cmd)  # radians
        cmd.drive.steering_angle_velocity = 0.0
        cmd.drive.speed = v
        cmd.drive.acceleration = self.acceleration
        cmd.drive.jerk = 10.0
        self.ackerman_control_pub_.publish(cmd)

        # self.last_cmd_time = now

    def try_publish(self):
        if self.have_steering and self.have_throttle:
            now = self.get_clock().now().nanoseconds * 1e-9
            source = choose_source(now, self.si_rx_time)
            if source == "vp":
                self.publish_control()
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
