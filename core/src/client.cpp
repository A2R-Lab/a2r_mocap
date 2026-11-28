#include "a2r_mocap/client.hpp"

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include <NatNetCAPI.h>
#include <NatNetClient.h>
#include <NatNetTypes.h>

namespace a2r_mocap {
namespace {

Version version_from(const unsigned char version[4])
{
    return {version[0], version[1], version[2], version[3]};
}

std::optional<double> valid_latency(double value)
{
    if (std::isfinite(value) && value >= 0.0) {
        return value;
    }
    return std::nullopt;
}

}  // namespace

class MocapClient::Impl {
public:
    explicit Impl(ClientConfig client_config) : config(std::move(client_config)) {}

    static void NATNET_CALLCONV frame_callback(sFrameOfMocapData* data, void* user_data)
    {
        if (data == nullptr || user_data == nullptr) {
            return;
        }
        static_cast<Impl*>(user_data)->receive_frame(*data);
    }

    void receive_frame(const sFrameOfMocapData& data)
    {
        const auto receive_time = std::chrono::steady_clock::now();
        if (!accept_frames.load(std::memory_order_acquire)) {
            return;
        }

        Frame frame;
        frame.reference_frame = "motive_world";
        frame.timing.frame_number = static_cast<std::uint64_t>(data.iFrame);
        frame.timing.local_receive_time = receive_time;

        if (server_clock_frequency != 0 && data.TransmitTimestamp != 0 &&
            data.CameraDataReceivedTimestamp != 0 &&
            data.TransmitTimestamp >= data.CameraDataReceivedTimestamp) {
            frame.timing.software_latency_seconds = valid_latency(
                static_cast<double>(data.TransmitTimestamp - data.CameraDataReceivedTimestamp) /
                static_cast<double>(server_clock_frequency));
        }
        if (server_clock_frequency != 0 && data.TransmitTimestamp != 0 &&
            data.CameraMidExposureTimestamp != 0 &&
            data.TransmitTimestamp >= data.CameraMidExposureTimestamp) {
            frame.timing.system_latency_seconds = valid_latency(
                static_cast<double>(data.TransmitTimestamp - data.CameraMidExposureTimestamp) /
                static_cast<double>(server_clock_frequency));
        }
        if (natnet_client != nullptr && data.TransmitTimestamp != 0) {
            frame.timing.transit_latency_seconds =
                valid_latency(natnet_client->SecondsSinceHostTimestamp(data.TransmitTimestamp));
        }
        if (natnet_client != nullptr && data.CameraMidExposureTimestamp != 0) {
            frame.timing.client_latency_seconds = valid_latency(
                natnet_client->SecondsSinceHostTimestamp(data.CameraMidExposureTimestamp));
        }

        frame.rigid_bodies.reserve(data.nRigidBodies > 0 ? static_cast<std::size_t>(data.nRigidBodies) : 0U);
        for (int index = 0; index < data.nRigidBodies; ++index) {
            const sRigidBodyData& source = data.RigidBodies[index];
            const auto name = rigid_body_names.find(source.ID);
            frame.rigid_bodies.push_back({
                source.ID,
                name == rigid_body_names.end() ? "rigid_body_" + std::to_string(source.ID) : name->second,
                {{source.x, source.y, source.z}, {source.qx, source.qy, source.qz, source.qw}},
                (source.params & 0x01) != 0,
                source.MeanError});
        }

        frame.markers.reserve(data.nLabeledMarkers > 0 ? static_cast<std::size_t>(data.nLabeledMarkers) : 0U);
        for (int index = 0; index < data.nLabeledMarkers; ++index) {
            const sMarker& source = data.LabeledMarkers[index];
            int model_id = 0, member_id = 0;
            NatNet_DecodeID(source.ID, &model_id, &member_id);
            frame.markers.push_back({
                static_cast<std::uint32_t>(source.ID), model_id, member_id,
                {source.x, source.y, source.z}, source.size,
                (source.params & 0x01) != 0, (source.params & 0x02) != 0,
                (source.params & 0x04) != 0, (source.params & 0x10) != 0,
                source.residual});
        }
        if (data.OtherMarkers != nullptr) {
            frame.unlabeled_markers.reserve(data.nOtherMarkers > 0 ? static_cast<std::size_t>(data.nOtherMarkers) : 0U);
            for (int index = 0; index < data.nOtherMarkers; ++index) {
                const auto& marker = data.OtherMarkers[index];
                frame.unlabeled_markers.push_back({marker[0], marker[1], marker[2]});
            }
        }

        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            latest_frame = std::move(frame);
            ++reception_sequence;
        }
        frame_cv.notify_all();
    }

    ClientConfig config;
    std::unique_ptr<NatNetClient> natnet_client;
    ServerInfo cached_server_info;
    SceneDescription cached_scene;
    std::unordered_map<int, std::string> rigid_body_names;
    std::optional<Frame> latest_frame;
    std::uint64_t reception_sequence = 0;
    bool connected = false;
    std::atomic<bool> accept_frames{false};
    std::uint64_t server_clock_frequency = 0;
    mutable std::mutex frame_mutex;
    std::condition_variable frame_cv;
};

MocapClient::MocapClient(ClientConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {}

MocapClient::~MocapClient() { disconnect(); }

void MocapClient::connect()
{
    if (impl_->connected) {
        return;
    }
    if (impl_->config.server_address.empty() || impl_->config.local_address.empty()) {
        throw std::invalid_argument("server_address and local_address must not be empty");
    }
    if (impl_->config.connection_type == ConnectionType::Multicast && impl_->config.multicast_address.empty()) {
        throw std::invalid_argument("multicast_address must not be empty for a multicast connection");
    }

    impl_->natnet_client = std::make_unique<NatNetClient>();
    impl_->accept_frames.store(false, std::memory_order_release);
    const ErrorCode callback_result = impl_->natnet_client->SetFrameReceivedCallback(&Impl::frame_callback, impl_.get());
    if (callback_result != ErrorCode_OK) {
        impl_->natnet_client.reset();
        throw std::runtime_error("failed to register NatNet frame callback: error " + std::to_string(callback_result));
    }

    sNatNetClientConnectParams parameters;
    parameters.connectionType = impl_->config.connection_type == ConnectionType::Unicast
        ? ConnectionType_Unicast : ConnectionType_Multicast;
    parameters.serverAddress = impl_->config.server_address.c_str();
    parameters.localAddress = impl_->config.local_address.c_str();
    parameters.serverCommandPort = impl_->config.command_port;
    parameters.serverDataPort = impl_->config.data_port;
    parameters.multicastAddress = impl_->config.connection_type == ConnectionType::Multicast
        ? impl_->config.multicast_address.c_str() : nullptr;

    const ErrorCode connect_result = impl_->natnet_client->Connect(parameters);
    if (connect_result != ErrorCode_OK) {
        impl_->natnet_client.reset();
        throw std::runtime_error("NatNet connection failed: error " + std::to_string(connect_result));
    }

    sServerDescription server_description;
    const ErrorCode server_result = impl_->natnet_client->GetServerDescription(&server_description);
    if (server_result != ErrorCode_OK || !server_description.HostPresent) {
        disconnect();
        throw std::runtime_error("NatNet server description failed: error " + std::to_string(server_result));
    }

    sDataDescriptions* descriptions = nullptr;
    const ErrorCode descriptions_result = impl_->natnet_client->GetDataDescriptionList(&descriptions);
    if (descriptions_result != ErrorCode_OK || descriptions == nullptr) {
        disconnect();
        throw std::runtime_error("NatNet data-description lookup failed: error " + std::to_string(descriptions_result));
    }

    std::unordered_map<int, std::string> names;
    SceneDescription scene;
    for (int index = 0; index < descriptions->nDataDescriptions; ++index) {
        const sDataDescription& description = descriptions->arrDataDescriptions[index];
        if (description.type == Descriptor_RigidBody && description.Data.RigidBodyDescription != nullptr) {
            const sRigidBodyDescription& rigid_body = *description.Data.RigidBodyDescription;
            names.emplace(rigid_body.ID, rigid_body.szName);
            RigidBodyDefinition definition;
            definition.id = rigid_body.ID;
            definition.name = rigid_body.szName;
            if (rigid_body.MarkerPositions != nullptr) {
                for (int marker_index = 0; marker_index < rigid_body.nMarkers; ++marker_index) {
                    const auto& p = rigid_body.MarkerPositions[marker_index];
                    definition.markers.push_back({
                        {p[0], p[1], p[2]},
                        rigid_body.MarkerRequiredLabels ? rigid_body.MarkerRequiredLabels[marker_index] : 0,
                        rigid_body.szMarkerNames && rigid_body.szMarkerNames[marker_index]
                            ? rigid_body.szMarkerNames[marker_index] : ""});
                }
            }
            scene.rigid_bodies.push_back(std::move(definition));
        } else if (description.type == Descriptor_Camera && description.Data.CameraDescription != nullptr) {
            const auto& camera = *description.Data.CameraDescription;
            scene.cameras.push_back({camera.strName,
                {{camera.x, camera.y, camera.z}, {camera.qx, camera.qy, camera.qz, camera.qw}}});
        }
    }
    NatNet_FreeDescriptions(descriptions);

    unsigned char client_version[4];
    NatNet_GetVersion(client_version);
    impl_->cached_server_info = {
        server_description.szHostApp,
        version_from(server_description.HostAppVersion),
        version_from(server_description.NatNetVersion),
        version_from(client_version)};
    impl_->server_clock_frequency = server_description.HighResClockFrequency;
    impl_->rigid_body_names = std::move(names);
    impl_->cached_scene = std::move(scene);
    {
        std::lock_guard<std::mutex> lock(impl_->frame_mutex);
        impl_->latest_frame.reset();
        impl_->reception_sequence = 0;
    }
    impl_->connected = true;
    impl_->accept_frames.store(true, std::memory_order_release);
}

void MocapClient::disconnect() noexcept
{
    if (!impl_) {
        return;
    }
    impl_->accept_frames.store(false, std::memory_order_release);
    try {
        if (impl_->natnet_client) {
            impl_->natnet_client->Disconnect();
            impl_->natnet_client.reset();
        }
    } catch (...) {
    }
    impl_->connected = false;
    impl_->server_clock_frequency = 0;
    impl_->cached_server_info = {};
    impl_->cached_scene = {};
    impl_->rigid_body_names.clear();
    {
        std::lock_guard<std::mutex> lock(impl_->frame_mutex);
        impl_->latest_frame.reset();
    }
    impl_->frame_cv.notify_all();
}

bool MocapClient::is_connected() const noexcept { return impl_->connected; }

ServerInfo MocapClient::server_info() const
{
    if (!impl_->connected) {
        throw std::runtime_error("MocapClient is not connected");
    }
    return impl_->cached_server_info;
}

SceneDescription MocapClient::scene_description() const
{
    if (!impl_->connected) {
        throw std::runtime_error("MocapClient is not connected");
    }
    return impl_->cached_scene;
}

std::optional<Frame> MocapClient::latest_frame() const
{
    std::lock_guard<std::mutex> lock(impl_->frame_mutex);
    return impl_->latest_frame;
}

std::optional<Frame> MocapClient::wait_for_next_frame(std::chrono::milliseconds timeout)
{
    if (timeout.count() < 0) {
        throw std::invalid_argument("timeout must not be negative");
    }
    if (!impl_->connected) {
        throw std::runtime_error("MocapClient is not connected");
    }
    std::unique_lock<std::mutex> lock(impl_->frame_mutex);
    const std::uint64_t sequence = impl_->reception_sequence;
    if (!impl_->frame_cv.wait_for(lock, timeout, [this, sequence] {
            return impl_->reception_sequence != sequence;
        })) {
        return std::nullopt;
    }
    return impl_->latest_frame;
}

}  // namespace a2r_mocap
