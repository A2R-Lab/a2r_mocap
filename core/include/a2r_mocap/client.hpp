#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "a2r_mocap/types.hpp"

namespace a2r_mocap {

enum class ConnectionType { Unicast, Multicast };

struct ClientConfig {
    std::string server_address;
    std::string local_address;
    ConnectionType connection_type = ConnectionType::Unicast;
    std::uint16_t command_port = 1510;
    std::uint16_t data_port = 1511;
    std::string multicast_address = "239.255.42.99";
};

class MocapClient {
public:
    explicit MocapClient(ClientConfig config);
    ~MocapClient();

    MocapClient(const MocapClient&) = delete;
    MocapClient& operator=(const MocapClient&) = delete;

    void connect();
    void disconnect() noexcept;

    bool is_connected() const noexcept;
    ServerInfo server_info() const;
    SceneDescription scene_description() const;
    std::optional<Frame> latest_frame() const;
    std::optional<Frame> wait_for_next_frame(std::chrono::milliseconds timeout);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace a2r_mocap
