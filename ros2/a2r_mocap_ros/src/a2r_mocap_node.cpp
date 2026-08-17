#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "a2r_mocap/client.hpp"
#include "a2r_mocap/transforms.hpp"

namespace {
constexpr char motive_world[] = "motive_world";

bool valid_ros_name(const std::string& name)
{
    static const std::regex expression("[A-Za-z][A-Za-z0-9_]*");
    return std::regex_match(name, expression);
}
}  // namespace

class MocapNode final : public rclcpp::Node {
public:
    MocapNode()
        : Node("a2r_mocap_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false),
          tf_broadcaster_(*this)
    {
        const std::string server_address = declare_parameter<std::string>("server_address", "");
        const std::string local_address = declare_parameter<std::string>("local_address", "");
        const std::string connection_type = declare_parameter<std::string>("connection_type", "unicast");
        const auto command_port = declare_parameter<int>("command_port", 1510);
        const auto data_port = declare_parameter<int>("data_port", 1511);
        const std::string multicast_address = declare_parameter<std::string>("multicast_address", "239.255.42.99");
        target_frame_ = declare_parameter<std::string>("target_frame", motive_world);
        const auto rigid_bodies = declare_parameter<std::vector<std::string>>("rigid_bodies", std::vector<std::string>{});
        publish_pose_topics_ = declare_parameter<bool>("publish_pose_topics", true);
        publish_tf_ = declare_parameter<bool>("publish_tf", true);

        if (target_frame_.empty()) throw std::invalid_argument("target_frame must not be empty");
        if (command_port < 0 || command_port > 65535 || data_port < 0 || data_port > 65535) {
            throw std::invalid_argument("command_port and data_port must be in 0..65535");
        }
        allowed_bodies_.insert(rigid_bodies.begin(), rigid_bodies.end());
        a2r_mocap::ClientConfig config;
        config.server_address = server_address;
        config.local_address = local_address;
        config.command_port = static_cast<std::uint16_t>(command_port);
        config.data_port = static_cast<std::uint16_t>(data_port);
        config.multicast_address = multicast_address;
        if (connection_type == "unicast") config.connection_type = a2r_mocap::ConnectionType::Unicast;
        else if (connection_type == "multicast") config.connection_type = a2r_mocap::ConnectionType::Multicast;
        else throw std::invalid_argument("connection_type must be unicast or multicast");

        client_ = std::make_unique<a2r_mocap::MocapClient>(std::move(config));
        client_->connect();
        worker_ = std::thread(&MocapNode::worker_loop, this);
    }

    ~MocapNode() override
    {
        running_.store(false);
        if (worker_.joinable()) worker_.join();
        if (client_) client_->disconnect();
    }

private:
    void worker_loop()
    {
        while (running_.load()) {
            try {
                const auto frame = client_->wait_for_next_frame(std::chrono::milliseconds(100));
                if (!frame) continue;
                publish_frame(*frame);
            } catch (const std::exception& error) {
                if (running_.load()) RCLCPP_ERROR(get_logger(), "Mocap worker stopped: %s", error.what());
                return;
            }
        }
    }

    void publish_frame(const a2r_mocap::Frame& raw_frame)
    {
        a2r_mocap::Frame frame = raw_frame;
        if (target_frame_ != motive_world) {
            geometry_msgs::msg::TransformStamped transform;
            try {
                transform = tf_buffer_.lookupTransform(target_frame_, motive_world, tf2::TimePointZero);
            } catch (const tf2::TransformException& error) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Cannot transform motive_world to %s: %s", target_frame_.c_str(), error.what());
                return;
            }
            frame = a2r_mocap::transform_frame(frame, target_frame_, {
                {transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z},
                {transform.transform.rotation.x, transform.transform.rotation.y,
                 transform.transform.rotation.z, transform.transform.rotation.w}});
        }

        const auto steady_now = std::chrono::steady_clock::now();
        const rclcpp::Time ros_now = now();
        double measurement_age = std::chrono::duration<double>(steady_now - frame.timing.local_receive_time).count();
        if (frame.timing.client_latency_seconds) measurement_age += *frame.timing.client_latency_seconds;
        const rclcpp::Time stamp = ros_now - rclcpp::Duration::from_seconds(measurement_age);

        for (const a2r_mocap::RigidBody& body : frame.rigid_bodies) {
            if (!body.tracking_valid || (!allowed_bodies_.empty() && allowed_bodies_.count(body.name) == 0)) continue;
            if (!valid_ros_name(body.name)) {
                if (invalid_names_.insert(body.name).second) {
                    RCLCPP_ERROR(get_logger(), "Skipping invalid Motive rigid-body name '%s'", body.name.c_str());
                }
                continue;
            }
            if (publish_pose_topics_) {
                auto& publisher = publishers_[body.name];
                if (!publisher) {
                    publisher = create_publisher<geometry_msgs::msg::PoseStamped>(
                        "mocap/" + body.name + "/pose", rclcpp::SensorDataQoS());
                }
                geometry_msgs::msg::PoseStamped pose;
                pose.header.frame_id = target_frame_;
                pose.header.stamp = stamp;
                pose.pose.position.x = body.pose.position.x;
                pose.pose.position.y = body.pose.position.y;
                pose.pose.position.z = body.pose.position.z;
                pose.pose.orientation.x = body.pose.orientation.x;
                pose.pose.orientation.y = body.pose.orientation.y;
                pose.pose.orientation.z = body.pose.orientation.z;
                pose.pose.orientation.w = body.pose.orientation.w;
                publisher->publish(pose);
            }
            if (publish_tf_) {
                geometry_msgs::msg::TransformStamped transform;
                transform.header.frame_id = target_frame_;
                transform.header.stamp = stamp;
                transform.child_frame_id = body.name;
                transform.transform.translation.x = body.pose.position.x;
                transform.transform.translation.y = body.pose.position.y;
                transform.transform.translation.z = body.pose.position.z;
                transform.transform.rotation.x = body.pose.orientation.x;
                transform.transform.rotation.y = body.pose.orientation.y;
                transform.transform.rotation.z = body.pose.orientation.z;
                transform.transform.rotation.w = body.pose.orientation.w;
                tf_broadcaster_.sendTransform(transform);
            }
        }
    }

    std::unique_ptr<a2r_mocap::MocapClient> client_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> publishers_;
    std::unordered_set<std::string> allowed_bodies_;
    std::unordered_set<std::string> invalid_names_;
    std::string target_frame_;
    bool publish_pose_topics_ = true;
    bool publish_tf_ = true;
    std::atomic<bool> running_{true};
    std::thread worker_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<MocapNode>());
    } catch (const std::exception& error) {
        std::fprintf(stderr, "a2r_mocap_node: %s\n", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
