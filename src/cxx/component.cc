#include "cxx/context.hh"
#include "cxx/controller/motion.hh"
#include "cxx/lua_context.hh"
#include "cxx/navigation.hh"
#include "cxx/record_session.hh"
#include "cxx/util/node_mixin.hh"

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tunnel_sentry_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/rmcs_msgs.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace rmcs::navigation {

class Navigation final
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs::navigation::NodeMixin {
private:
    static constexpr auto kCmdVelTimeout = std::chrono::milliseconds{500};
    static constexpr auto kMaxCmdVelLatencySec = 0.2;
    //缓冲池存256ms的历史IMU角，用于cmd_vel的延迟补偿
    static constexpr auto kYawHistorySize = std::size_t{256};
    static constexpr auto kNan = std::numeric_limits<double>::quiet_NaN();
    static inline auto kVecNaN = Eigen::Vector2d{kNan, kNan};

    struct YawSample {
        std::chrono::steady_clock::time_point timestamp{};
        double yaw = kNan;
    };

    std::atomic<std::uint16_t> lua_tick_count = 0;
    double pending_climb_world_yaw = kNan;
    double pending_tunnel_world_yaw = kNan;
    double pending_align_world_yaw = kNan;

    std::chrono::steady_clock::duration cmd_vel_latency{0};
    std::array<YawSample, kYawHistorySize> yaw_history{};
    std::size_t yaw_history_head = 0;
    std::size_t yaw_history_count = 0;
    std::uint64_t last_cmd_vel_seq = 0;
    double cmd_vel_anchor_yaw = kNan;

    details::LuaContext lua{*this};
    details::Navigation nav{*this};
    details::RmcsContext rmcs{*this};

    details::RecordSession record{
        std::filesystem::path{ament_index_cpp::get_package_share_directory("rmcs-navigation")}
            / "scripts/record-control.sh",
        std::filesystem::path{std::getenv("HOME") ? std::getenv("HOME") : "/root"}
            / "env_setup.bash",
        std::getenv("RMCS_RECORD_STATE_DIR") ? std::getenv("RMCS_RECORD_STATE_DIR")
                                           : "/tmp/rmcs-navigation"};

    MotionFsm motion{*this};

    struct Command {
        using ChassisMode = rmcs_msgs::ChassisMode;
        using SentryEventCounts = std::unordered_map<rmcs_msgs::SentryEvent, std::uint16_t>;

        OutputInterface<bool> enable_control;
        OutputInterface<bool> enable_autoaim;
        OutputInterface<bool> track_building_only;

        OutputInterface<bool> enable_supercap;
        OutputInterface<ChassisMode> chassis_behavior;
        OutputInterface<Eigen::Vector2d> chassis_speed;
        OutputInterface<Eigen::Vector2d> gimbal_toward;
        OutputInterface<double> climb_cross_direction;
        OutputInterface<bool> climb_is_climb;
        OutputInterface<double> tunnel_direction;
        OutputInterface<bool> tunnel_finish;
        OutputInterface<rmcs_msgs::TunnelMode> tunnel_mode;
        OutputInterface<double> align_direction;
        OutputInterface<bool> gimbal_fold;
        OutputInterface<bool> track_rune;
        OutputInterface<bool> automatic_resurrection;
        OutputInterface<SentryEventCounts> sentry_events;

        explicit Command(Navigation& component) {
            component.register_output("/rmcs_navigation/enable_control", enable_control, true);
            component.register_output("/rmcs_navigation/enable_autoaim", enable_autoaim, true);
            component.register_output(
                "/rmcs_navigation/track_building_only", track_building_only, false);

            component.register_output("/rmcs_navigation/enable_supercap", enable_supercap, false);
            component.register_output(
                "/rmcs_navigation/chassis_behavior", chassis_behavior, ChassisMode::AUTO);
            component.register_output("/rmcs_navigation/chassis_velocity", chassis_speed, kVecNaN);
            component.register_output("/rmcs_navigation/gimbal_toward", gimbal_toward, kVecNaN);
            component.register_output(
                "/rmcs_navigation/request/cross_direction", climb_cross_direction, kNan);
            component.register_output("/rmcs_navigation/request/is_climb", climb_is_climb, false);
            component.register_output(
                "/rmcs_navigation/request/tunnel_direction", tunnel_direction, kNan);
            component.register_output(
                "/rmcs_navigation/request/tunnel_finish", tunnel_finish, false);
            component.register_output(
                "/rmcs_navigation/request/tunnel_mode", tunnel_mode, rmcs_msgs::TunnelMode::UP);
            component.register_output(
                "/rmcs_navigation/request/align_direction", align_direction, kNan);
            component.register_output("/rmcs_navigation/request/gimbal_fold", gimbal_fold, false);
            component.register_output("/rmcs_navigation/request/track_rune", track_rune, false);
            component.register_output(
                "/rmcs_navigation/automatic_resurrection", automatic_resurrection, true);
            component.register_output(
                "/rmcs_navigation/sentry_events", sentry_events, SentryEventCounts{});
        }
    } command{*this};

    auto record_gimbal_yaw(std::chrono::steady_clock::time_point now, double yaw) -> void {
        if (!std::isfinite(yaw))
            return;

        yaw_history[yaw_history_head] = {.timestamp = now, .yaw = yaw};
        yaw_history_head = (yaw_history_head + 1) % kYawHistorySize;
        if (yaw_history_count < kYawHistorySize)
            ++yaw_history_count;
    }

    auto lookup_gimbal_yaw(
        std::chrono::steady_clock::time_point target, double fallback) const -> double {
        if (yaw_history_count == 0)
            return fallback;

        const auto sample_at = [this](std::size_t age) -> const YawSample& {
            return yaw_history[(yaw_history_head + kYawHistorySize - 1 - age) % kYawHistorySize];
        };

        const auto& newest = sample_at(0);
        if (target >= newest.timestamp)
            return newest.yaw;

        const auto& oldest = sample_at(yaw_history_count - 1);
        if (target <= oldest.timestamp)
            return oldest.yaw;

        for (std::size_t age = 1; age < yaw_history_count; ++age) {
            const auto& older = sample_at(age);
            if (older.timestamp <= target) {
                const auto& newer = sample_at(age - 1);
                const auto span =
                    std::chrono::duration<double>(newer.timestamp - older.timestamp).count();
                if (span <= 0.0)
                    return newer.yaw;

                const auto alpha =
                    std::chrono::duration<double>(target - older.timestamp).count() / span;
                const auto diff =
                    std::atan2(std::sin(newer.yaw - older.yaw), std::cos(newer.yaw - older.yaw));
                return older.yaw + alpha * diff;
            }
        }
        return oldest.yaw;
    }

    auto sync_blackboard(std::chrono::steady_clock::time_point now) {
        const auto pos = nav.check_position_with_age();
        const auto x = pos.x;
        const auto y = pos.y;
        const auto yaw = pos.yaw;
        const auto tf_time = now
                           - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                 std::chrono::duration<double>{pos.age_sec});

        // 高频查询 TF 是不对的，所以应该先缓存一份
        motion.context.current_world_yaw = yaw;
        motion.context.current_gimbal_yaw_at_tf =
            lookup_gimbal_yaw(tf_time, motion.context.current_gimbal_yaw);
        ++motion.context.yaw_sample;
        motion.context.x = x;
        motion.context.y = y;

        auto& blackboard = lua.blackboard();

        auto user = blackboard["user"].get<sol::table>();
        user["health"] = *rmcs.robot_health;
        user["bullet"] = *rmcs.robot_bullet;
        user["chassis_power_limit"] = *rmcs.chassis_power_limit_referee;
        user["x"] = x;
        user["y"] = y;
        user["yaw"] = yaw;

        auto game = blackboard["game"].get<sol::table>();
        game["stage"] = rmcs_msgs::to_string(*rmcs.game_stage);
        game["enemy_outpost_hp"] = *rmcs.enemy_outpost_hp;
        game["enemy_base_hp"] = *rmcs.enemy_base_hp;

        auto play = blackboard["play"].get<sol::table>();
        play["rswitch"] = rmcs_msgs::to_string(*rmcs.switch_right);
        play["lswitch"] = rmcs_msgs::to_string(*rmcs.switch_left);
        play["rotary_knob"] = rmcs_msgs::to_string(*rmcs.rotary_knob_switch);

        auto autoaim = blackboard["autoaim"].get<sol::table>();
        autoaim["should_control"] = *rmcs.auto_aim_should_control;

        auto map_command = blackboard["map_command"].get<sol::table>();
        map_command["x"] = *rmcs.map_command_x;
        map_command["y"] = *rmcs.map_command_y;

        auto energy = blackboard["energy"].get<sol::table>();
        energy["small"] = *rmcs.ally_small_energy_core_state;
        energy["big"] = *rmcs.ally_big_energy_core_state;

        auto meta = blackboard["meta"].get<sol::table>();
        meta["timestamp"] = this->now().seconds();
    }

public:
    explicit Navigation()
        : rclcpp::Node{get_component_name(), node::option()} {
        
        //读取并限制通信延迟参数
        const auto latency_sec = std::clamp(
            this->get_parameter_or<double>("cmd_vel_latency", 0.025), 0.0, kMaxCmdVelLatencySec);
        cmd_vel_latency =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>{latency_sec});

        rmcs.init();

        lua.inject("record_ready", [this] { return record.snapshot().ready; });
        lua.inject("record_active", [this] { return record.snapshot().active; });
        lua.inject("record_status", [this] { return record.snapshot().status; });
        lua.inject("start_record", [this] { return record.start(); });
        lua.inject("finish_record", [this] { return record.finish(); });
        lua.inject("abort_record", [this] { return record.abort(); });

        lua.inject(
            "update_enable_control", [this](bool enable) { *command.enable_control = enable; });
        lua.inject("send_target", [this](double x, double y) { nav.send_target(x, y); });
        lua.inject("cancel_target", [this] { nav.cancel_target(); });
        lua.inject("reset_navigation_state", [this] {
            nav.reset();
            motion.reset();

            yaw_history_head = 0;
            yaw_history_count = 0;
            last_cmd_vel_seq = 0;
            cmd_vel_anchor_yaw = kNan;

            pending_climb_world_yaw = kNan;
            pending_tunnel_world_yaw = kNan;
            pending_align_world_yaw = kNan;
            *command.chassis_speed = Eigen::Vector2d::Zero();
            *command.gimbal_toward = kVecNaN;
            *command.climb_cross_direction = kNan;
            *command.climb_is_climb = false;
            *command.tunnel_direction = kNan;
            *command.tunnel_finish = false;
            *command.tunnel_mode = rmcs_msgs::TunnelMode::UP;
            *command.align_direction = kNan;
            *command.gimbal_fold = false;
            *command.enable_supercap = false;
        });
        lua.inject(
            "switch_topic_forward", [this](bool enable) { nav.switch_topic_forward(enable); });
        lua.inject(
            "set_local_map_ignored",
            [this](bool ignored, double timeout_seconds, double speed_scale) {
                return nav.set_local_map_ignored(ignored, timeout_seconds, speed_scale);
            });
        lua.inject("update_gimbal_direction", [this](double yaw, double pitch) {
            motion.context.target_gimbal_toward = {yaw, pitch};
        });
        lua.inject(
            "switch_motion_mode", [this](const std::string& mode) { motion.switch_mode(mode); });
        lua.inject("update_under_attack", [this](bool yes) { motion.context.under_attack = yes; });
        lua.inject(
            "update_supercap_boost", [this](bool enable) { *command.enable_supercap = enable; });
        lua.inject("update_track_rune", [this](bool enable) { *command.track_rune = enable; });
        lua.inject("update_track_building_only", [this](bool enable) {
            *command.track_building_only = enable;
        });
        lua.inject("set_automatic_resurrection", [this](bool enable) {
            *command.automatic_resurrection = enable;
        });

        lua.inject("set_climb_direction", [this](double world_yaw) {
            if (std::isfinite(world_yaw)) {
                pending_climb_world_yaw = world_yaw;
            } else {
                pending_climb_world_yaw = kNan;
                *command.climb_cross_direction = kNan;
            }
        });
        lua.inject(
            "set_climb_switch", [this](bool is_climb) { *command.climb_is_climb = is_climb; });
        lua.inject("get_climb_status", [this] { return *rmcs.climber_status; });

        lua.inject("set_tunnel_direction", [this](double world_yaw) {
            *command.tunnel_finish = false;
            if (std::isfinite(world_yaw)) {
                pending_tunnel_world_yaw = world_yaw;
            } else {
                pending_tunnel_world_yaw = kNan;
                *command.tunnel_direction = kNan;
            }
        });
        lua.inject(
            "set_tunnel_finish", [this](bool enable) { *command.tunnel_finish = enable; });
        lua.inject("set_tunnel_mode", [this](const std::string& mode) {
            if (mode == "up") {
                *command.tunnel_mode = rmcs_msgs::TunnelMode::UP;
            } else if (mode == "down") {
                *command.tunnel_mode = rmcs_msgs::TunnelMode::DOWN;
            } else if (mode == "plain") {
                *command.tunnel_mode = rmcs_msgs::TunnelMode::PLAIN;
            } else {
                throw std::invalid_argument{"invalid tunnel mode: " + mode};
            }
        });
        lua.inject("get_tunnel_status", [this] { return *rmcs.tunnel_status; });

        lua.inject("set_chassis_align", [this](double world_yaw) {
            if (std::isfinite(world_yaw)) {
                pending_align_world_yaw = world_yaw;
            } else {
                pending_align_world_yaw = kNan;
                *command.align_direction = kNan;
            }
        });
        lua.inject("get_chassis_align_status", [this] { return *rmcs.align_status; });

        lua.inject("set_gimbal_fold", [this](bool fold) { *command.gimbal_fold = fold; });
        lua.inject("get_gimbal_fold_state", [this] { return *rmcs.gimbal_fold_state; });

        lua.inject("relocalize", [this] { nav.relocalize(rmcs.robot_id->color()); });

        lua.inject("sentry_event", [this](const std::string& name) {
            using SentryEvent = rmcs_msgs::SentryEvent;
            static const auto table = std::unordered_map<std::string, SentryEvent>{
                {"SWITCH_POSE_ATTACK", SentryEvent::SWITCH_POSE_ATTACK},
                {"SWITCH_POSE_DEFENSE", SentryEvent::SWITCH_POSE_DEFENSE},
                {"SWITCH_POSE_MOVE", SentryEvent::SWITCH_POSE_MOVE},
                {"SWITCH_POSE_POWERED_ATTACK", SentryEvent::SWITCH_POSE_POWERED_ATTACK},
                {"SWITCH_POSE_POWERED_DEFENSE", SentryEvent::SWITCH_POSE_POWERED_DEFENSE},
                {"SWITCH_POSE_POWERED_MOVE", SentryEvent::SWITCH_POSE_POWERED_MOVE},
                {"CONFIRM_REBIRTH", SentryEvent::CONFIRM_REBIRTH},
                {"CONFIRM_INSTANT_REBIRTH", SentryEvent::CONFIRM_INSTANT_REBIRTH},
                {"EXCHANGE_AMMO_SUPPLY_POINT", SentryEvent::EXCHANGE_AMMO_SUPPLY_POINT},
                {"EXCHANGE_AMMO_REMOTE", SentryEvent::EXCHANGE_AMMO_REMOTE},
                {"EXCHANGE_HP_REMOTE", SentryEvent::EXCHANGE_HP_REMOTE},
                {"ACTIVATE_ENERGY_CORE", SentryEvent::ACTIVATE_ENERGY_CORE},
            };

            if (const auto it = table.find(name); it != table.end()) {
                ++(*command.sentry_events)[it->second];
            } else {
                node::warn("Unknown sentry event: {}", name);
            }
        });

        node::info("Navigation is initialized");
    }

    auto before_updating() -> void override { rmcs.ensure_defaults(); }

    auto update() -> void override {
        const auto now = std::chrono::steady_clock::now();
        const auto gimbal_direction = fast_tf::cast<rmcs_description::tunnel_sentry::OdomGimbalImu>(
            rmcs_description::tunnel_sentry::BottomYawLink::DirectionVector{
                Eigen::Vector3d::UnitX()},
            *rmcs.tf);
        const auto current_gimbal_yaw = std::atan2(gimbal_direction->y(), gimbal_direction->x());
        motion.context.current_gimbal_yaw = current_gimbal_yaw;
        record_gimbal_yaw(now, current_gimbal_yaw);

        if (lua_tick_count++ == 10) [[unlikely]] {
            lua_tick_count = 0;
            sync_blackboard(now);
            lua.tick();
        }

        {
            *command.chassis_speed = Eigen::Vector2d::Zero();
            *command.gimbal_toward = Eigen::Vector2d::Zero();
            *command.chassis_behavior = rmcs_msgs::ChassisMode::SPIN_FAST;
        }

        const auto nav_cmd = nav.current_command();
        if (nav_cmd.seq != last_cmd_vel_seq) {
            last_cmd_vel_seq = nav_cmd.seq;
            cmd_vel_anchor_yaw =
                lookup_gimbal_yaw(nav_cmd.timestamp - cmd_vel_latency, current_gimbal_yaw);
        }

        const auto elapsed = now - nav_cmd.timestamp;
        if (elapsed > kCmdVelTimeout) {
            motion.context.target_chassis_speed = Eigen::Vector2d::Zero();
        } else if (
            const auto current_world_yaw = motion.gimbal_odom2world(current_gimbal_yaw);
            std::isfinite(nav_cmd.world_yaw) && std::isfinite(current_world_yaw)) {
            const auto delta_yaw = nav_cmd.world_yaw - current_world_yaw;
            motion.context.target_chassis_speed = Eigen::Rotation2Dd{delta_yaw} * nav_cmd.speed;
        } else if (std::isfinite(cmd_vel_anchor_yaw) && std::isfinite(current_gimbal_yaw)) {
            const auto delta_yaw = cmd_vel_anchor_yaw - current_gimbal_yaw;
            motion.context.target_chassis_speed = Eigen::Rotation2Dd{delta_yaw} * nav_cmd.speed;
        } else {
            motion.context.target_chassis_speed = nav_cmd.speed;
        }

        const auto cmd = motion.spin_once();
        if (std::isfinite(pending_climb_world_yaw)) {
            const auto target = motion.world2gimbal_odom(pending_climb_world_yaw);
            if (std::isfinite(target)) {
                *command.climb_cross_direction = target;
                pending_climb_world_yaw = kNan;
            }
        }
        if (std::isfinite(pending_tunnel_world_yaw)) {
            const auto target = motion.world2gimbal_odom(pending_tunnel_world_yaw);
            if (std::isfinite(target)) {
                *command.tunnel_direction = target;
                pending_tunnel_world_yaw = kNan;
            }
        }
        if (std::isfinite(pending_align_world_yaw)) {
            const auto target = motion.world2gimbal_odom(pending_align_world_yaw);
            if (std::isfinite(target)) {
                *command.align_direction = target;
                pending_align_world_yaw = kNan;
            }
        }
        if (*command.enable_control) {
            *command.chassis_speed = cmd.chassis_speed;
            *command.gimbal_toward = cmd.gimbal_toward;
            *command.chassis_behavior = cmd.chassis_mode;
        }
    }
};

} // namespace rmcs::navigation

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs::navigation::Navigation, rmcs_executor::Component)
