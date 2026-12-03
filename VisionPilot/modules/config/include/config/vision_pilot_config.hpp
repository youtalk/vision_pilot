#pragma once

#include <filesystem>
#include <string>
#include <engine/onnx_engine.hpp>
#include <models/inference.hpp>

namespace vpe = visionpilot::engine;
namespace vpm = visionpilot::models;

enum class SourceMode { Ros2 = 0, V4l2 = 1, Video = 2 };

struct SourceConfig {
    SourceMode  mode         = SourceMode::Video;
    std::string input_video;
    std::string input_vehicle_speed;
    std::string dataset;
    bool        video_realtime = true;
    bool        video_loop     = false;
    std::string input_camera_topic   = "/camera/image";
    std::string input_radar_topic    = "/radar/points";
    int         radar_sync_slop_ms   = 80;
    std::string v4l2_device  = "/dev/video0";
    int         v4l2_fps     = 10;
};

// struct PipelineConfig {
//     bool initial_inference_check = true;
// };

struct Config {
    vpe::Config engine;
    vpm::Config inference;
    SourceConfig      source;
    // PipelineConfig    pipeline;
    // Print per-frame fusion debug logs
    bool              fusion_debug   = false;
    // Directory with wheel_white.png / wheel_green.png for steering HUD
    std::string       wheel_dir;

    std::string vehicle_speed_topic;
    std::string vehicle_steering_topic;
    std::string vehicle_acceleration_topic;

    double speed_limit;
    double L;
    double standstill_gap_m;  // the gap that the planner keeps to a stopped lead (m)
    bool   closing_speed;     // false: the planner takes the range rate as the lead speed

    // Non-empty: the DRM driver name (rcar-vcon on the X5H). KmsDisplay then
    // shows every rendered frame on that device's connected DisplayPort monitor.
    std::string kms_display;
    bool visualization_on = false;
    bool webrtc_on = false;
    int webrtc_port;

    // Dashboard `stack` endpoint: WebSocket, JSON messages of the ADAS dashboard schema 1
    bool dashboard_on = false;
    int dashboard_port = 8090;
    std::string dashboard_device;   // `device` in hello and status; empty leaves it out
    // WebRTC sends the resized camera image without the HUD (the dashboard's camera window)
    bool stream_raw_camera = false;
    double dashboard_rear_axle_m = 0.0;  // meters from the rear axle (ego origin) to the H origin

    // Rerun logging: when enabled, per-frame data is streamed directly to an
    // .rrd recording ready to open in Rerun viewer.
    bool        rrd_on  = false;
    std::string rrd_log = "visionpilot.rrd";

    // Fault injection for the S-CORE D-slow scenario: after SIGUSR1, every
    // frame waits this long before it publishes.
    int fault_inject_delay_ms = 200;
};

static std::string find_config(const std::string& filename) {
    const std::string local  = "config/" + filename;
    const std::string system = "/usr/share/visionpilot/config/" + filename;

    if (std::filesystem::exists(local))  return local;
    if (std::filesystem::exists(system)) return system;

    throw std::runtime_error("Config file not found: " + filename);
}

// Load from key=value .conf file. Expands ~ to $HOME.
// Throws std::runtime_error on missing or invalid config.
Config load_vision_pilot_config();

// Resolve config path from --config <path>, VISIONPILOT_CONFIG env var,
// or default candidates. Returns empty string if nothing found.
std::string resolve_vision_pilot_config_path(int argc, char** argv);

SourceMode parse_source_mode(const std::string& value);

// Short label for debug overlay (video / device path / ROS topic).
std::string source_label(const SourceConfig& source);
