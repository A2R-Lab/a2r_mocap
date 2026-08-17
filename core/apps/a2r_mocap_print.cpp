#include "a2r_mocap/client.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
std::atomic<bool> running{true};

void handle_signal(int) { running.store(false); }

std::uint16_t parse_port(const std::string& value, const std::string& option)
{
    const unsigned long parsed = std::stoul(value);
    if (parsed > 65535) {
        throw std::invalid_argument(option + " must be in 0..65535");
    }
    return static_cast<std::uint16_t>(parsed);
}

void print_usage(std::ostream& output)
{
    output << "Usage: a2r_mocap_print --server <ip> --local <ip> [options]\n"
           << "  --connection <unicast|multicast>\n"
           << "  --command-port <port>\n"
           << "  --data-port <port>\n"
           << "  --multicast-address <ip>\n";
}

void print_latency(const char* name, const std::optional<double>& value)
{
    if (value) {
        std::cout << " " << name << "=" << *value << "s";
    }
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        a2r_mocap::ClientConfig config;
        for (int index = 1; index < argc; ++index) {
            const std::string argument = argv[index];
            if (argument == "--help") {
                print_usage(std::cout);
                return 0;
            }
            if (index + 1 == argc) {
                throw std::invalid_argument("missing value for " + argument);
            }
            const std::string value = argv[++index];
            if (argument == "--server") config.server_address = value;
            else if (argument == "--local") config.local_address = value;
            else if (argument == "--connection") {
                if (value == "unicast") config.connection_type = a2r_mocap::ConnectionType::Unicast;
                else if (value == "multicast") config.connection_type = a2r_mocap::ConnectionType::Multicast;
                else throw std::invalid_argument("--connection must be unicast or multicast");
            } else if (argument == "--command-port") config.command_port = parse_port(value, argument);
            else if (argument == "--data-port") config.data_port = parse_port(value, argument);
            else if (argument == "--multicast-address") config.multicast_address = value;
            else throw std::invalid_argument("unknown argument: " + argument);
        }
        if (config.server_address.empty() || config.local_address.empty()) {
            throw std::invalid_argument("--server and --local are required");
        }

        std::signal(SIGINT, handle_signal);
        a2r_mocap::MocapClient client(config);
        client.connect();
        const a2r_mocap::ServerInfo server = client.server_info();
        std::cout << "NatNet SDK " << server.client_sdk_version.major << "." << server.client_sdk_version.minor
                  << "." << server.client_sdk_version.patch << "." << server.client_sdk_version.build
                  << ", server " << server.application_name << " " << server.application_version.major << "."
                  << server.application_version.minor << "." << server.application_version.patch << "."
                  << server.application_version.build << "\n";

        std::uint64_t frames = 0;
        auto report_start = std::chrono::steady_clock::now();
        std::optional<a2r_mocap::Frame> latest;
        while (running.load()) {
            if (auto frame = client.wait_for_next_frame(std::chrono::milliseconds(100))) {
                latest = std::move(frame);
                ++frames;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now - report_start < std::chrono::seconds(1)) continue;
            const double seconds = std::chrono::duration<double>(now - report_start).count();
            std::cout << std::fixed << std::setprecision(3) << "rate=" << frames / seconds << " Hz";
            if (latest) {
                std::cout << " frame=" << latest->timing.frame_number;
                print_latency("system", latest->timing.system_latency_seconds);
                print_latency("software", latest->timing.software_latency_seconds);
                print_latency("transit", latest->timing.transit_latency_seconds);
                print_latency("client", latest->timing.client_latency_seconds);
                std::cout << "\n";
                for (const a2r_mocap::RigidBody& body : latest->rigid_bodies) {
                    std::cout << "  " << body.name << " id=" << body.id << " valid=" << body.tracking_valid
                              << " p=(" << body.pose.position.x << ", " << body.pose.position.y << ", "
                              << body.pose.position.z << ") q=(" << body.pose.orientation.x << ", "
                              << body.pose.orientation.y << ", " << body.pose.orientation.z << ", "
                              << body.pose.orientation.w << ") mean_error=" << body.mean_error << "\n";
                }
            } else {
                std::cout << " (no frames received)\n";
            }
            frames = 0;
            report_start = now;
        }
        client.disconnect();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "a2r_mocap_print: " << error.what() << "\n";
        print_usage(std::cerr);
        return 1;
    }
}
