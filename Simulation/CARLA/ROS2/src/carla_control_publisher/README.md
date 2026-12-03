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

## **Parameters**

| Name | Type | Default | Description |
|------|------|----------|-------------|
| `publish_rate` | float | 10.0 Hz | Frequency at which control messages are published to CARLA. |
| `host` | string | `localhost` | CARLA server host, for the hero lights. |
| `port` | int | 2000 | CARLA server port, for the hero lights. |


## **Example Usage**

### **Run the Node**
```bash
ros2 run carla_control_publisher pub_carla_control 