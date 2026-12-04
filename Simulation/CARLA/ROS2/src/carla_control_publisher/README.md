# **CarlaControlPublisher Node**

## **Overview**
The `CarlaControlPublisher` node is a ROS 2 interface for merging steering and longitudinal (throttle & brake) control commands to the **CARLA Simulator**.  
It subscribes to steering and throttle command topics and publishes corresponding control messages to the CARLA ego vehicle.  


## **Published Topics**

| Topic | Message Type | Description |
|--------|---------------|-------------|
| `/carla/hero/vehicle_control_cmd` | `carla_msgs/msg/CarlaEgoVehicleControl` | Publishes combined throttle, steering, and braking commands to control the ego vehicle in CARLA. |



## **Subscribed Topics**

| Topic | Message Type | Description |
|--------|---------------|-------------|
| `/vehicle/steering_cmd` | `std_msgs/msg/Float32` | Receives desired tire steering angle in radians |
| `/vehicle/throttle_cmd` | `std_msgs/msg/Float32` | Receives normalized throttle command input (-1.0 to 1.0). Negative is to reduce speed by braking|


## **Hero lights**

CARLA does not light the hero by itself, so this node does it through the CARLA Python API:

- Hazard lights: on from a Safety Island stop (`arbiter.choose_source`) or a VisionPilot AEB (a command below -5.0 m/s²) until the car drives off, that is, until its speed rises 1 m/s above the lowest speed since then (`arbiter.hazard`). adas-dashboard holds its AEB alert by the same rule.
- Brake lights: on while CARLA applies a brake above 0.1 (`get_control().brake`), whoever commands it. The threshold hides the small brake that the speed controller applies to hold a speed.

The node sets the lights only when they change. If CARLA is not reachable, it logs a warning and keeps publishing commands.

## **Steering wheel of the demo console**

A person can steer the hero with the steering wheel of the demo console, while VisionPilot keeps the speed. The console server sends the turn of the wheel as UDP datagrams to `127.0.0.1:<driver_port>`: a number from -1 (full left) to 1 while a hand holds the wheel, and `r` after it let go. The node answers each datagram with the mode of its driver.

The turn does not go to the tires as it is. VisionPilot's lateral controller is made for a car near the center of its lane. At 20 m/s it answers an offset of 1.2 m with the full lock, so the car cannot go back to VisionPilot at any place. The driver (`driver.py`) uses the CARLA map and has these modes:

- `hand`: the turn sets the heading of the car from the lane, 4 degrees at the full turn. So the car moves sideways at a steady rate, 1.4 m/s at 20 m/s.
- `wait`: as `hand`, but a car is beside the ego on the side of the turn, so the car stays in its lane.
- `settle`: the hand let go. The car goes to the center of the nearest lane.
- `vp`: the car is within 0.4 m of the center and within 1 degree of the lane, and VisionPilot's own angle was calm for 1 s (it asks for less than 1 m/s² beside the curve of the lane). VisionPilot steers again. Its estimate of the lane offset swings for about 3 s after the car entered a new lane, so the center alone is not enough. After 10 s of settle, VisionPilot steers again in any case.

The driver adds 2 m/s² of lateral acceleration at most. It does not leave the driving lanes of its direction: toward a side with no lane, the car goes 0.8 m from the center line at most. It brings back a car that is out of the lanes. With the environment variable `DRIVER_LANES` (for example `-2,-3`), only these lane ids count as lanes. A Safety Island stop wins over the wheel. The wheel needs the CARLA connection of the hero lights.

## **Parameters**

| Name | Type | Default | Description |
|------|------|----------|-------------|
| `publish_rate` | float | 10.0 Hz | Frequency at which control messages are published to CARLA. |
| `host` | string | `localhost` | CARLA server host, for the hero lights. |
| `port` | int | 2000 | CARLA server port, for the hero lights. |
| `driver_port` | int | 8073 | UDP port on 127.0.0.1 for the steering wheel of the demo console. |


## **Example Usage**

### **Run the Node**
```bash
ros2 run carla_control_publisher pub_carla_control 