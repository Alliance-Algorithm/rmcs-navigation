#include "cxx/navigation.hh"
#include "cxx/util/node_mixin.hh"
#include "cxx/util/service.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <unistd.h>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace rmcs::navigation::details {

struct Navigation::Impl : rmcs::navigation::NodeMixin {

    using GoalAction = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ClientGoalHandle<GoalAction>;
    using GoalResult = GoalHandle::WrappedResult;
    using GoalClient = rclcpp_action::Client<GoalAction>;
    using GoalSubscription = rclcpp::Subscription<geometry_msgs::msg::PoseStamped>;
    using PoseStamped = geometry_msgs::msg::PoseStamped;

    using TfBuffer = tf2_ros::Buffer;
    using TfListener = tf2_ros::TransformListener;
    using Twist = geometry_msgs::msg::Twist;

    static constexpr auto kPositionEpsilon = 1e-2;
    static constexpr auto kNavigateToPoseActionName = "/navigate_to_pose";
    static constexpr auto kWorldFrame = "world";
    static constexpr auto kBaseFrame = "base_link";
    static constexpr auto kMoveBaseGoalTopic = "/move_base_simple/goal";
    static constexpr auto kGoalPoseTopic = "/goal_pose";
    static constexpr auto kLocalMapIgnoreTopic = "/rmcs_navigation/ignore_local_map";
    static constexpr auto kRelocalizeTriggerFifo = "/tmp/rmcs-localization/relocalize/trigger";
    static constexpr auto kServerNotReadyWarnInterval = std::chrono::seconds{5};
    static constexpr auto kLocalMapIgnoreWatchInterval = std::chrono::milliseconds{100};
    static constexpr auto kMaxSpeedScale = 1.5;
    static constexpr auto kDefaultCmdVelLatencySec = 0.025;
    static constexpr auto kMaxCmdVelLatencySec = 0.2;
    static constexpr auto kMaxTfAgeSec = 0.25;

    struct Target final {
        double x = std::numeric_limits<double>::quiet_NaN();
        double y = std::numeric_limits<double>::quiet_NaN();

        auto operator==(const Target& rhs) const noexcept -> bool {
            return std::abs(x - rhs.x) <= Impl::kPositionEpsilon
                && std::abs(y - rhs.y) <= Impl::kPositionEpsilon;
        }
    };

    rclcpp::Node& node;

    // TF Query
    std::shared_ptr<TfBuffer> tf_buffer = std::make_shared<TfBuffer>(node.get_clock());
    std::shared_ptr<TfListener> tf_listener =
        std::make_shared<TfListener>(*tf_buffer, &node, false);

    // Navigation Action
    std::shared_ptr<GoalClient> client =
        rclcpp_action::create_client<GoalAction>(&node, kNavigateToPoseActionName);
    GoalAction::Goal navigation_goal_message = [] {
        auto message = GoalAction::Goal{};
        message.pose.header.frame_id = kWorldFrame;
        message.pose.pose.orientation.w = 1.0;
        message.pose.pose.orientation.x = 0.0;
        message.pose.pose.orientation.y = 0.0;
        message.pose.pose.orientation.z = 0.0;
        return message;
    }();

    // Topic Forwarding (Optional)
    std::shared_ptr<GoalSubscription> move_base_goal_subscription;
    std::shared_ptr<GoalSubscription> goal_pose_subscription;
    bool topic_forward_enabled = false;

    // Localization Trigger (FIFO)
    // 触发：向 /tmp/rmcs-localization/relocalize/trigger 写入 "red"/"blue"
    // 结果：独立线程监听 /tmp/rmcs-navigation/relocalize/result 并打日志
    std::thread service_thread;
    std::atomic<bool> stop_service{false};

    // Goal Runtime State
    std::shared_ptr<GoalHandle> current_goal_handle;
    std::optional<Target> active_goal;

    // cmd_vel Subscription
    std::shared_ptr<rclcpp::Subscription<Twist>> cmd_vel_subscription;
    mutable std::mutex cmd_vel_mutex;
    double cmd_vel_latency_sec = kDefaultCmdVelLatencySec;
    Eigen::Vector2d latest_cmd_vel = Eigen::Vector2d::Zero();
    std::chrono::steady_clock::time_point latest_cmd_vel_time{};
    std::uint64_t latest_cmd_vel_seq = 0;
    double latest_cmd_vel_world_yaw = std::numeric_limits<double>::quiet_NaN();

    // Local Map Ignore Gate
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr local_map_ignore_publisher;
    rclcpp::TimerBase::SharedPtr local_map_ignore_watchdog;
    std::mutex local_map_ignore_mutex;
    std::optional<std::chrono::steady_clock::time_point> local_map_ignore_deadline;
    bool local_map_ignored = false;
    std::atomic<double> local_map_ignore_speed_scale = 1.0;

    std::uint64_t latest_request_id = 0;
    std::chrono::steady_clock::time_point last_server_not_ready_warn_time{};

    auto has_same_goal(const Target& goal) const -> bool {
        return active_goal.has_value() && *active_goal == goal;
    }

    auto ensure_server_ready() -> bool {
        if (client->action_server_is_ready())
            return true;

        auto now = std::chrono::steady_clock::now();
        if (now - last_server_not_ready_warn_time >= kServerNotReadyWarnInterval) {
            warn("{} action server is not available", kNavigateToPoseActionName);
            last_server_not_ready_warn_time = now;
        }
        return false;
    }

    auto update_target_message(const Target& goal) -> void {
        navigation_goal_message.pose.header.stamp = node.now();
        navigation_goal_message.pose.pose.position.x = goal.x;
        navigation_goal_message.pose.pose.position.y = goal.y;
    }

    auto publish_local_map_ignored(bool ignored) -> void {
        auto message = std_msgs::msg::Bool{};
        message.data = ignored;
        local_map_ignore_publisher->publish(message);
    }

    auto log_result(const Target& goal, rclcpp_action::ResultCode code) const -> void {
        switch (code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            info("navigation goal reached: x={}, y={}", goal.x, goal.y);
            return;
        case rclcpp_action::ResultCode::ABORTED:
            warn("navigation goal aborted: x={}, y={}", goal.x, goal.y);
            return;
        case rclcpp_action::ResultCode::CANCELED:
            info("navigation goal canceled: x={}, y={}", goal.x, goal.y);
            return;
        default:
            warn("navigation goal finished with unknown status: x={}, y={}", goal.x, goal.y);
            return;
        }
    }

    auto send_target(const Target& goal, std::uint64_t request_id) -> void {
        update_target_message(goal);

        auto options = GoalClient::SendGoalOptions{};
        options.goal_response_callback = //
            [request_id, this, goal](const std::shared_ptr<GoalHandle>& handle) {
                if (!handle) {
                    if (request_id == latest_request_id)
                        active_goal.reset();

                    warn("navigate_to_pose goal rejected: x={}, y={}", goal.x, goal.y);
                    return;
                }

                auto should_cancel = request_id != latest_request_id;
                if (!should_cancel)
                    current_goal_handle = handle;

                if (should_cancel) {
                    client->async_cancel_goal(handle);
                    return;
                }
            };
        options.result_callback = [this, goal, request_id](const GoalResult& result) {
            if (request_id != latest_request_id)
                return;

            active_goal.reset();
            current_goal_handle.reset();
            log_result(goal, result.code);
        };

        client->async_send_goal(navigation_goal_message, options);
    }

    auto make_topic_forward_subscription(std::string_view topic) {
        return node.create_subscription<PoseStamped>(
            std::string{topic}, 10,
            [this, topic = std::string{topic}](const std::unique_ptr<PoseStamped>& message) {
                if (!message)
                    return;

                auto& position = message->pose.position;
                send_target(position.x, position.y);
                info("forward {} -> ({:.1}, {:.1})", topic, position.x, position.y);
            });
    }

public:
    explicit Impl(rclcpp::Node& node)
        : node{node} {
        cmd_vel_latency_sec = std::clamp(
            node.get_parameter_or<double>("cmd_vel_latency", kDefaultCmdVelLatencySec), 0.0,
            kMaxCmdVelLatencySec);

        auto cmd_vel_topic = node.get_parameter_or<std::string>("command_vel_name", "/cmd_vel");
        cmd_vel_subscription = node.create_subscription<Twist>(
            cmd_vel_topic, 10, [this](const std::unique_ptr<Twist>& msg) {
                std::lock_guard lock{cmd_vel_mutex};
                const auto recv_time = std::chrono::steady_clock::now();
                const auto plan_time =
                    this->node.now() - rclcpp::Duration::from_seconds(cmd_vel_latency_sec);
                const auto world_yaw = lookup_world_yaw(plan_time);

                latest_cmd_vel = {msg->linear.x, msg->linear.y};
                latest_cmd_vel_time = recv_time;
                latest_cmd_vel_world_yaw = world_yaw;
                ++latest_cmd_vel_seq;
            });

        const auto local_map_ignore_qos =
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        local_map_ignore_publisher =
            node.create_publisher<std_msgs::msg::Bool>(kLocalMapIgnoreTopic, local_map_ignore_qos);
        publish_local_map_ignored(false);

        local_map_ignore_watchdog = node.create_wall_timer(kLocalMapIgnoreWatchInterval, [this] {
            auto should_restore = false;
            {
                std::lock_guard lock{local_map_ignore_mutex};
                if (local_map_ignore_deadline.has_value()
                    && std::chrono::steady_clock::now() >= *local_map_ignore_deadline) {
                    local_map_ignore_deadline.reset();
                    local_map_ignored = false;
                    local_map_ignore_speed_scale.store(1.0, std::memory_order::relaxed);
                    publish_local_map_ignored(false);
                    should_restore = true;
                }
            }

            if (should_restore)
                warn("local map ignore timeout, restore local map");
        });

        service_thread = std::thread{[this] {
            auto service = util::make_service<"relocalize">(
                util::make_action<"result">([this](std::string_view data) {
                    if (data.starts_with("SUCCESS"))
                        info("relocalize {}", data);
                    else
                        warn("relocalize {}", data);
                }));
            info("relocalize result fifo at /tmp/rmcs-navigation/relocalize/");
            while (!stop_service.load(std::memory_order::relaxed)) {
                service.spin_once();
                std::this_thread::sleep_for(std::chrono::milliseconds{100});
            }
        }};
    }

    ~Impl() {
        stop_service.store(true, std::memory_order::relaxed);
        if (service_thread.joinable())
            service_thread.join();

        {
            std::lock_guard lock{local_map_ignore_mutex};
            local_map_ignore_deadline.reset();
            local_map_ignore_speed_scale.store(1.0, std::memory_order::relaxed);
            if (local_map_ignored) {
                local_map_ignored = false;
                publish_local_map_ignored(false);
            }
        }

        auto current_handle = std::exchange(current_goal_handle, std::shared_ptr<GoalHandle>{});
        active_goal.reset();
        ++latest_request_id;

        if (current_handle)
            client->async_cancel_goal(current_handle);
    }

    auto get_logger() const -> rclcpp::Logger { return node.get_logger(); }

    auto send_target(double x, double y) -> void {
        auto goal = Target{.x = x, .y = y};
        if (has_same_goal(goal))
            return;

        if (!ensure_server_ready())
            return;

        if (has_same_goal(goal))
            return;

        active_goal = goal;
        auto request_id = ++latest_request_id;
        auto cancel_handle = std::exchange(current_goal_handle, std::shared_ptr<GoalHandle>{});

        if (cancel_handle)
            client->async_cancel_goal(cancel_handle);

        send_target(goal, request_id);
    }

    auto cancel_target() -> void {
        active_goal.reset();
        ++latest_request_id;

        auto handle = std::exchange(current_goal_handle, std::shared_ptr<GoalHandle>{});
        if (handle)
            client->async_cancel_goal(handle);
    }

    auto reset() -> void {
        cancel_target();
        set_local_map_ignored(false, 0.0, 1.0);
        last_server_not_ready_warn_time = {};

        std::lock_guard lock{cmd_vel_mutex};
        tf_buffer->clear();
        latest_cmd_vel.setZero();
        latest_cmd_vel_time = {};
        latest_cmd_vel_seq = 0;
        latest_cmd_vel_world_yaw = std::numeric_limits<double>::quiet_NaN();
    }

    auto relocalize(rmcs_msgs::RobotColor color) const -> void {
        if (color == rmcs_msgs::RobotColor::UNKNOWN) {
            warn("relocalize ignored: robot color is unknown");
            return;
        }

        const auto mode = (color == rmcs_msgs::RobotColor::BLUE) ? std::string_view{"blue"}
                                                                 : std::string_view{"red"};

        const auto fd = ::open(kRelocalizeTriggerFifo, O_WRONLY | O_NONBLOCK);
        if (fd < 0) {
            warn("relocalize ignored: trigger fifo {} is not available", kRelocalizeTriggerFifo);
            return;
        }

        const auto written = ::write(fd, mode.data(), mode.size());
        ::close(fd);
        if (written != static_cast<ssize_t>(mode.size())) {
            warn("relocalize failed: cannot write to trigger fifo {}", kRelocalizeTriggerFifo);
            return;
        }
        info("relocalize triggered: mode={}", mode);
    }

    auto switch_topic_forward(bool enable) -> void {
        if (topic_forward_enabled == enable)
            return;

        topic_forward_enabled = enable;
        if (topic_forward_enabled) {
            move_base_goal_subscription = make_topic_forward_subscription(kMoveBaseGoalTopic);
            goal_pose_subscription = make_topic_forward_subscription(kGoalPoseTopic);
            info("goal topic forwarding enabled");
            return;
        }

        move_base_goal_subscription.reset();
        goal_pose_subscription.reset();
        info("goal topic forwarding disabled");
    }

    auto set_local_map_ignored(bool ignored, double timeout_seconds, double speed_scale) -> bool {
        if (!ignored) {
            {
                std::lock_guard lock{local_map_ignore_mutex};
                local_map_ignore_deadline.reset();
                local_map_ignored = false;
                local_map_ignore_speed_scale.store(1.0, std::memory_order::relaxed);
                publish_local_map_ignored(false);
            }
            info("local map ignore disabled");
            return true;
        }

        if (!(timeout_seconds > 0.0)) {
            fuck("ignore local map requires a positive timeout, got {}", timeout_seconds);
            return false;
        }

        if (!std::isfinite(speed_scale) || !(speed_scale > 0.0 && speed_scale <= kMaxSpeedScale)) {
            fuck(
                "ignore local map requires speed scale in (0, {}], got {}", kMaxSpeedScale,
                speed_scale);
            return false;
        }

        if (local_map_ignore_publisher->get_subscription_count() == 0) {
            fuck(
                "ignore local map failed: no costmap layer subscribed to {}", kLocalMapIgnoreTopic);
            return false;
        }

        {
            std::lock_guard lock{local_map_ignore_mutex};
            local_map_ignore_speed_scale.store(speed_scale, std::memory_order::relaxed);
            const auto timeout = std::chrono::duration<double>{timeout_seconds};
            local_map_ignore_deadline =
                std::chrono::steady_clock::now()
                + std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout);
            local_map_ignored = true;
            publish_local_map_ignored(true);
        }
        info(
            "local map ignored for {:.1f}s, speed scale {:.2f}", timeout_seconds, speed_scale);
        return true;
    }

    static auto extract_yaw(const geometry_msgs::msg::Quaternion& rotation) noexcept -> double {
        const auto sin_yaw = 2.0 * ((rotation.w * rotation.z) + (rotation.x * rotation.y));
        const auto cos_yaw = 1.0 - (2.0 * ((rotation.y * rotation.y) + (rotation.z * rotation.z)));
        return std::atan2(sin_yaw, cos_yaw);
    }

    auto lookup_world_yaw(const rclcpp::Time& query_time) const -> double {
        constexpr auto kNan = std::numeric_limits<double>::quiet_NaN();
        if (query_time.nanoseconds() > 0) {
            try {
                const auto transform =
                    tf_buffer->lookupTransform(kWorldFrame, kBaseFrame, query_time);
                return extract_yaw(transform.transform.rotation);
            } catch (const tf2::TransformException&) {
            }
        }
        try {
            const auto transform =
                tf_buffer->lookupTransform(kWorldFrame, kBaseFrame, tf2::TimePointZero);
            return extract_yaw(transform.transform.rotation);
        } catch (const tf2::TransformException&) {
            return kNan;
        }
    }

    auto check_position_with_age() const -> PositionSample {
        try {
            const auto transform =
                tf_buffer->lookupTransform(kWorldFrame, kBaseFrame, tf2::TimePointZero);
            const auto& translation = transform.transform.translation;
            const auto yaw = extract_yaw(transform.transform.rotation);

            auto age_sec = 0.0;
            const auto& stamp = transform.header.stamp;
            if (stamp.sec != 0 || stamp.nanosec != 0) {
                const auto tf_time = rclcpp::Time{stamp, node.get_clock()->get_clock_type()};
                age_sec = std::clamp((node.now() - tf_time).seconds(), 0.0, kMaxTfAgeSec);
            }

            return {
                .x = translation.x,
                .y = translation.y,
                .yaw = yaw,
                .age_sec = age_sec,
            };
        } catch (const tf2::TransformException&) {
            return {};
        }
    }

    auto check_position() const -> std::tuple<double, double, double> {
        const auto sample = check_position_with_age();
        return {sample.x, sample.y, sample.yaw};
    }
};

Navigation::Navigation(rclcpp::Node& node) noexcept
    : pimpl{std::make_unique<Impl>(node)} {}

Navigation::~Navigation() noexcept = default;

auto Navigation::reset() -> void { pimpl->reset(); }

auto Navigation::send_target(double x, double y) -> void { pimpl->send_target(x, y); }

auto Navigation::cancel_target() -> void { pimpl->cancel_target(); }

auto Navigation::relocalize(rmcs_msgs::RobotColor color) -> void { pimpl->relocalize(color); }

auto Navigation::switch_topic_forward(bool enable) -> void { pimpl->switch_topic_forward(enable); }

auto Navigation::set_local_map_ignored(
    bool ignored, double timeout_seconds, double speed_scale) -> bool {
    return pimpl->set_local_map_ignored(ignored, timeout_seconds, speed_scale);
}

auto Navigation::check_position() const -> std::tuple<double, double, double> {
    return pimpl->check_position();
}

auto Navigation::check_position_with_age() const -> PositionSample {
    return pimpl->check_position_with_age();
}

auto Navigation::current_command() const -> Command {
    std::lock_guard lock{pimpl->cmd_vel_mutex};
    return {
        .speed = pimpl->latest_cmd_vel
            * pimpl->local_map_ignore_speed_scale.load(std::memory_order::relaxed),
        .timestamp = pimpl->latest_cmd_vel_time,
        .seq = pimpl->latest_cmd_vel_seq,
        .world_yaw = pimpl->latest_cmd_vel_world_yaw,
    };
}

} // namespace rmcs::navigation::details
