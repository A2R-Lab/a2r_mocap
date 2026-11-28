#include "a2r_mocap/transforms.hpp"

#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace a2r_mocap {
namespace {

Eigen::Quaterniond to_eigen(const Quaternion& quaternion)
{
    const Eigen::Quaterniond result(quaternion.w, quaternion.x, quaternion.y, quaternion.z);
    if (!std::isfinite(result.w()) || !std::isfinite(result.x()) ||
        !std::isfinite(result.y()) || !std::isfinite(result.z()) ||
        result.squaredNorm() == 0.0) {
        throw std::invalid_argument("quaternion must be finite and have non-zero norm");
    }
    return result.normalized();
}

Quaternion from_eigen(Eigen::Quaterniond quaternion)
{
    quaternion.normalize();
    return {quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w()};
}

Eigen::Vector3d to_eigen(const Vector3& vector)
{
    return {vector.x, vector.y, vector.z};
}

Vector3 from_eigen(const Eigen::Vector3d& vector)
{
    return {vector.x(), vector.y(), vector.z()};
}

}  // namespace

RigidTransform inverse(const RigidTransform& transform)
{
    const Eigen::Quaterniond rotation = to_eigen(transform.rotation);
    const Eigen::Quaterniond inverse_rotation = rotation.conjugate();
    return {from_eigen(-(inverse_rotation * to_eigen(transform.translation))), from_eigen(inverse_rotation)};
}

RigidTransform compose(const RigidTransform& a_from_b, const RigidTransform& b_from_c)
{
    const Eigen::Quaterniond a_rotation = to_eigen(a_from_b.rotation);
    const Eigen::Quaterniond b_rotation = to_eigen(b_from_c.rotation);
    return {
        from_eigen(a_rotation * to_eigen(b_from_c.translation) + to_eigen(a_from_b.translation)),
        from_eigen(a_rotation * b_rotation)};
}

Pose transform_pose(const Pose& pose, const RigidTransform& target_from_source)
{
    const Eigen::Quaterniond transform_rotation = to_eigen(target_from_source.rotation);
    const Eigen::Quaterniond pose_rotation = to_eigen(pose.orientation);
    return {
        from_eigen(transform_rotation * to_eigen(pose.position) + to_eigen(target_from_source.translation)),
        from_eigen(transform_rotation * pose_rotation)};
}

Frame transform_frame(
    const Frame& frame,
    const std::string& target_frame,
    const RigidTransform& target_from_source)
{
    if (target_frame.empty()) {
        throw std::invalid_argument("target frame must not be empty");
    }
    Frame transformed = frame;
    transformed.reference_frame = target_frame;
    for (RigidBody& rigid_body : transformed.rigid_bodies) {
        rigid_body.pose = transform_pose(rigid_body.pose, target_from_source);
    }
    const Eigen::Quaterniond rotation = to_eigen(target_from_source.rotation);
    const Eigen::Vector3d translation = to_eigen(target_from_source.translation);
    for (Marker& marker : transformed.markers) {
        marker.position = from_eigen(rotation * to_eigen(marker.position) + translation);
    }
    for (Vector3& marker : transformed.unlabeled_markers) {
        marker = from_eigen(rotation * to_eigen(marker) + translation);
    }
    return transformed;
}

}  // namespace a2r_mocap
