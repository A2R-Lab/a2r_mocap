#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace a2r_mocap {

struct Version {
    int major = 0;
    int minor = 0;
    int patch = 0;
    int build = 0;
};

struct Vector3 { double x = 0.0; double y = 0.0; double z = 0.0; };

// Component order is always x, y, z, w.
struct Quaternion { double x = 0.0; double y = 0.0; double z = 0.0; double w = 1.0; };

struct Pose { Vector3 position; Quaternion orientation; };

struct RigidBody {
    int id = -1;
    std::string name;
    Pose pose;
    bool tracking_valid = false;
    double mean_error = 0.0;
};

struct FrameTiming {
    std::uint64_t frame_number = 0;
    std::chrono::steady_clock::time_point local_receive_time;
    std::optional<double> system_latency_seconds;
    std::optional<double> software_latency_seconds;
    std::optional<double> transit_latency_seconds;
    std::optional<double> client_latency_seconds;
};

struct Frame {
    std::string reference_frame;
    FrameTiming timing;
    std::vector<RigidBody> rigid_bodies;
};

struct ServerInfo {
    std::string application_name;
    Version application_version;
    Version server_natnet_version;
    Version client_sdk_version;
};

}  // namespace a2r_mocap
