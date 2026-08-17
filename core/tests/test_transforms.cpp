#include "a2r_mocap/transforms.hpp"

#include <cassert>
#include <cmath>
#include <stdexcept>

namespace {
constexpr double epsilon = 1e-9;
bool near(double left, double right) { return std::abs(left - right) < epsilon; }
bool same_rotation(const a2r_mocap::Quaternion& left, const a2r_mocap::Quaternion& right)
{
    const double dot = left.x * right.x + left.y * right.y + left.z * right.z + left.w * right.w;
    return near(std::abs(dot), 1.0);
}
}  // namespace

int main()
{
    using namespace a2r_mocap;
    const Pose pose{{1.0, 2.0, 3.0}, {0.0, 0.0, 0.0, 1.0}};
    const RigidTransform identity{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
    const Pose unchanged = transform_pose(pose, identity);
    assert(near(unchanged.position.x, 1.0) && near(unchanged.position.y, 2.0) && near(unchanged.position.z, 3.0));
    assert(same_rotation(unchanged.orientation, pose.orientation));

    const double half_sqrt = std::sqrt(0.5);
    const RigidTransform rotated{{1.0, 2.0, 3.0}, {0.0, 0.0, half_sqrt, half_sqrt}};
    const Pose known = transform_pose({{1.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}}, rotated);
    assert(near(known.position.x, 1.0) && near(known.position.y, 3.0) && near(known.position.z, 3.0));
    assert(same_rotation(known.orientation, rotated.rotation));

    const RigidTransform composed = compose(rotated, inverse(rotated));
    assert(near(composed.translation.x, 0.0) && near(composed.translation.y, 0.0) && near(composed.translation.z, 0.0));
    assert(same_rotation(composed.rotation, identity.rotation));

    Frame frame{"motive_world", {42, std::chrono::steady_clock::now(), 0.1, 0.2, 0.3, 0.4},
                {{7, "box", pose, false, 0.01}}};
    const Frame transformed = transform_frame(frame, "map", rotated);
    assert(transformed.reference_frame == "map");
    assert(transformed.timing.frame_number == 42);
    assert(transformed.timing.client_latency_seconds == 0.4);
    assert(transformed.rigid_bodies.size() == 1);
    assert(transformed.rigid_bodies[0].id == 7 && transformed.rigid_bodies[0].name == "box");
    assert(!transformed.rigid_bodies[0].tracking_valid && near(transformed.rigid_bodies[0].mean_error, 0.01));

    bool threw = false;
    try { transform_pose(pose, {{}, {0.0, 0.0, 0.0, 0.0}}); }
    catch (const std::invalid_argument&) { threw = true; }
    assert(threw);
}
