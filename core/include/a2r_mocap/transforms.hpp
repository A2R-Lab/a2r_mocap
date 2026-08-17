#pragma once

#include <string>

#include "a2r_mocap/types.hpp"

namespace a2r_mocap {

struct RigidTransform {
    Vector3 translation;
    Quaternion rotation;
};

RigidTransform inverse(const RigidTransform& transform);

// compose(a_from_b, b_from_c) returns a_from_c.
RigidTransform compose(const RigidTransform& a_from_b, const RigidTransform& b_from_c);

// target_from_source transforms both position and orientation into target.
Pose transform_pose(const Pose& pose, const RigidTransform& target_from_source);

Frame transform_frame(
    const Frame& frame,
    const std::string& target_frame,
    const RigidTransform& target_from_source);

}  // namespace a2r_mocap
