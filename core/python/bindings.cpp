#include "a2r_mocap/client.hpp"
#include "a2r_mocap/transforms.hpp"

#include <cmath>
#include <limits>

#include <pybind11/chrono.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace a2r_mocap;

PYBIND11_MODULE(_a2r_mocap, module)
{
    py::class_<Version>(module, "Version")
        .def(py::init<>()).def_readwrite("major", &Version::major).def_readwrite("minor", &Version::minor)
        .def_readwrite("patch", &Version::patch).def_readwrite("build", &Version::build);
    py::class_<Vector3>(module, "Vector3")
        .def(py::init<>()).def_readwrite("x", &Vector3::x).def_readwrite("y", &Vector3::y).def_readwrite("z", &Vector3::z);
    py::class_<Quaternion>(module, "Quaternion")
        .def(py::init<>()).def_readwrite("x", &Quaternion::x).def_readwrite("y", &Quaternion::y)
        .def_readwrite("z", &Quaternion::z).def_readwrite("w", &Quaternion::w);
    py::class_<Pose>(module, "Pose").def(py::init<>())
        .def_readwrite("position", &Pose::position).def_readwrite("orientation", &Pose::orientation);
    py::class_<RigidBody>(module, "RigidBody").def(py::init<>())
        .def_readwrite("id", &RigidBody::id).def_readwrite("name", &RigidBody::name)
        .def_readwrite("pose", &RigidBody::pose).def_readwrite("tracking_valid", &RigidBody::tracking_valid)
        .def_readwrite("mean_error", &RigidBody::mean_error);
    py::class_<Marker>(module, "Marker").def(py::init<>())
        .def_readwrite("id", &Marker::id)
        .def_readwrite("model_id", &Marker::model_id)
        .def_readwrite("member_id", &Marker::member_id)
        .def_readwrite("position", &Marker::position)
        .def_readwrite("size", &Marker::size)
        .def_readwrite("occluded", &Marker::occluded)
        .def_readwrite("point_cloud_solved", &Marker::point_cloud_solved)
        .def_readwrite("model_filled", &Marker::model_filled)
        .def_readwrite("unlabeled", &Marker::unlabeled)
        .def_readwrite("residual", &Marker::residual);
    py::class_<MarkerDefinition>(module, "MarkerDefinition").def(py::init<>())
        .def_readwrite("position", &MarkerDefinition::position)
        .def_readwrite("required_label", &MarkerDefinition::required_label)
        .def_readwrite("name", &MarkerDefinition::name);
    py::class_<RigidBodyDefinition>(module, "RigidBodyDefinition").def(py::init<>())
        .def_readwrite("id", &RigidBodyDefinition::id)
        .def_readwrite("name", &RigidBodyDefinition::name)
        .def_readwrite("markers", &RigidBodyDefinition::markers);
    py::class_<Camera>(module, "Camera").def(py::init<>())
        .def_readwrite("name", &Camera::name).def_readwrite("pose", &Camera::pose);
    py::class_<SceneDescription>(module, "SceneDescription").def(py::init<>())
        .def_readwrite("reference_frame", &SceneDescription::reference_frame)
        .def_readwrite("rigid_bodies", &SceneDescription::rigid_bodies)
        .def_readwrite("cameras", &SceneDescription::cameras);
    py::class_<FrameTiming>(module, "FrameTiming")
        .def(py::init<>()).def_readwrite("frame_number", &FrameTiming::frame_number)
        .def_readwrite("system_latency_seconds", &FrameTiming::system_latency_seconds)
        .def_readwrite("software_latency_seconds", &FrameTiming::software_latency_seconds)
        .def_readwrite("transit_latency_seconds", &FrameTiming::transit_latency_seconds)
        .def_readwrite("client_latency_seconds", &FrameTiming::client_latency_seconds)
        .def_property_readonly("receive_age_seconds", [](const FrameTiming& timing) {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - timing.local_receive_time).count();
        });
    py::class_<Frame>(module, "Frame").def(py::init<>())
        .def_readwrite("reference_frame", &Frame::reference_frame).def_readwrite("timing", &Frame::timing)
        .def_readwrite("rigid_bodies", &Frame::rigid_bodies)
        .def_readwrite("markers", &Frame::markers)
        .def_readwrite("unlabeled_markers", &Frame::unlabeled_markers);
    py::class_<RigidTransform>(module, "RigidTransform").def(py::init<>())
        .def_readwrite("translation", &RigidTransform::translation).def_readwrite("rotation", &RigidTransform::rotation);
    py::class_<ServerInfo>(module, "ServerInfo").def(py::init<>())
        .def_readwrite("application_name", &ServerInfo::application_name)
        .def_readwrite("application_version", &ServerInfo::application_version)
        .def_readwrite("server_natnet_version", &ServerInfo::server_natnet_version)
        .def_readwrite("client_sdk_version", &ServerInfo::client_sdk_version);
    py::enum_<ConnectionType>(module, "ConnectionType")
        .value("UNICAST", ConnectionType::Unicast).value("MULTICAST", ConnectionType::Multicast);
    py::class_<ClientConfig>(module, "ClientConfig").def(py::init<>())
        .def_readwrite("server_address", &ClientConfig::server_address).def_readwrite("local_address", &ClientConfig::local_address)
        .def_readwrite("connection_type", &ClientConfig::connection_type).def_readwrite("command_port", &ClientConfig::command_port)
        .def_readwrite("data_port", &ClientConfig::data_port).def_readwrite("multicast_address", &ClientConfig::multicast_address);
    py::class_<MocapClient>(module, "MocapClient").def(py::init<ClientConfig>())
        .def("connect", &MocapClient::connect).def("disconnect", &MocapClient::disconnect)
        .def("is_connected", &MocapClient::is_connected).def("server_info", &MocapClient::server_info)
        .def("scene_description", &MocapClient::scene_description)
        .def("latest_frame", &MocapClient::latest_frame)
        .def("wait_for_next_frame", [](MocapClient& client, double timeout_seconds) {
            if (!std::isfinite(timeout_seconds) || timeout_seconds < 0.0 ||
                timeout_seconds > std::chrono::duration<double, std::milli>(
                    std::chrono::milliseconds::max()).count()) {
                throw std::invalid_argument("timeout_seconds must be finite, non-negative, and representable");
            }
            const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::duration<double>(timeout_seconds));
            py::gil_scoped_release release;
            return client.wait_for_next_frame(timeout);
        });
    module.def("inverse", &inverse);
    module.def("compose", &compose);
    module.def("transform_pose", &transform_pose);
    module.def("transform_frame", &transform_frame);
}
