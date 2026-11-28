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

struct Marker {
    std::uint32_t id = 0;
    int model_id = 0;
    int member_id = 0;
    Vector3 position;
    double size = 0.0;
    bool occluded = false;
    bool point_cloud_solved = false;
    bool model_filled = false;
    bool unlabeled = false;
    double residual = 0.0;
};

struct MarkerDefinition {
    Vector3 position;  // Rigid-body-local marker position.
    int required_label = 0;
    std::string name;
};

struct RigidBodyDefinition {
    int id = -1;
    std::string name;
    std::vector<MarkerDefinition> markers;
};

struct Camera {
    std::string name;
    Pose pose;
};

struct SceneDescription {
    std::string reference_frame = "motive_world";
    std::vector<RigidBodyDefinition> rigid_bodies;
    std::vector<Camera> cameras;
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
    std::vector<Marker> markers;
    std::vector<Vector3> unlabeled_markers;
};

struct ServerInfo {
    std::string application_name;
    Version application_version;
    Version server_natnet_version;
    Version client_sdk_version;
};

}  // namespace a2r_mocap
