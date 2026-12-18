#pragma once
#include "cxx/util/pimpl.hh"
#include <rclcpp/node.hpp>
#include <rmcs_msgs/robot_color.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <Eigen/Geometry>

namespace rmcs::navigation::details {

class Navigation {
    RMCS_PIMPL_DEFINITION(Navigation)
public:
    struct Command {
        Eigen::Vector2d speed;
        std::chrono::steady_clock::time_point timestamp;
        std::uint64_t seq = 0;
        double world_yaw = std::numeric_limits<double>::quiet_NaN();
    };

    struct PositionSample {
        double x = std::numeric_limits<double>::quiet_NaN();
        double y = std::numeric_limits<double>::quiet_NaN();
        double yaw = std::numeric_limits<double>::quiet_NaN();
        double age_sec = 0.0;
    };

    explicit Navigation(rclcpp::Node& node) noexcept;

    auto reset() -> void;

    /// 向 NAV2 下发 2D 导航目标（world 坐标系）。
    ///
    /// 行为说明：
    /// - 若与当前活跃目标在 epsilon 内相同，则直接忽略；
    /// - 若不同，会取消上一条活跃目标并发送新目标；
    /// - 若 action server 不可用，本次请求不会发送。
    ///
    /// 用法示例：
    /// - navigation.send_target(1.5, -2.0);
    auto send_target(double x, double y) -> void;

    /// 取消当前导航目标。
    ///
    /// 行为说明：
    /// - 清除活跃目标并使在途回调失效；
    /// - 若存在已接受的 goal，向 NAV2 发送取消请求；
    /// - 没有活跃目标时为 no-op。
    ///
    /// 用法示例：
    /// - navigation.cancel_target();
    auto cancel_target() -> void;

    /// 触发 rmcs_localization 重定位。
    ///
    /// 行为说明：
    /// - color 为 RED/BLUE 时，向 FIFO
    ///   /tmp/rmcs-localization/relocalize/trigger 写入 "red"/"blue"；
    /// - color 为 UNKNOWN 时直接拒绝并告警，不做兜底；
    /// - FIFO 不可用（定位端未启动）时，本次请求不会发送；
    /// - 重定位结果由定位端写入 /tmp/rmcs-navigation/relocalize/result，
    ///   本端监听并打印成功/失败日志。
    ///
    /// 用法示例：
    /// - navigation.relocalize(rmcs_msgs::RobotColor::RED);
    auto relocalize(rmcs_msgs::RobotColor color) -> void;

    /// 查询当前位姿（world -> base_link）。
    ///
    /// 返回值：
    /// - tuple 第 1 项：x（米）；
    /// - tuple 第 2 项：y（米）；
    /// - tuple 第 3 项：yaw（弧度）。
    ///
    /// 行为说明：
    /// - 若 TF 查询失败，会返回 {nan, nan, nan}。
    ///
    /// 用法示例：
    /// - auto [x, y, yaw] = navigation.check_position();
    auto check_position() const -> std::tuple<double, double, double>;

    /// 查询当前位姿（world -> base_link）及该 TF 的年龄（秒）。
    auto check_position_with_age() const -> PositionSample;

    /// 开关 goal topic 转发功能（可选）。
    ///
    /// 行为说明：
    /// - enable=true 时，订阅 `/move_base_simple/goal` 和 `/goal_pose`；
    /// - 收到 PoseStamped 后，会提取 `pose.position.{x,y}` 并调用 send_target；
    /// - enable=false 时，取消上述订阅并停止转发。
    ///
    /// 用法示例：
    /// - navigation.switch_topic_forward(true);
    /// - navigation.switch_topic_forward(false);
    auto switch_topic_forward(bool enable) -> void;

    /// 临时让局部代价地图忽略 /local_map。
    ///
    /// 行为说明：
    /// - ignored=true 时发布锁存状态，局部代价地图在 timeout_seconds 后自动恢复；
    /// - speed_scale 仅在该忽略状态期间生效，作用于发往底盘的 cmd_vel；
    ///   speed_scale=1.0 表示不缩放，>1 表示加速，范围 (0, 1.5]；
    /// - ignored=false 时立即恢复，并取消自动恢复计时、复位 speed_scale；
    /// - 若没有 costmap gate 层订阅该状态，返回 false。
    ///
    /// 用法示例：
    /// - navigation.set_local_map_ignored(true, 30.0, 1.3);
    /// - navigation.set_local_map_ignored(false, 0.0, 1.0);
    auto set_local_map_ignored(bool ignored, double timeout_seconds, double speed_scale) -> bool;

    /// 获取最近一次 cmd_vel 速度和时间戳。
    /// local_map ignore 激活时，speed 已按 speed_scale 缩放。
    auto current_command() const -> Command;
};

} // namespace rmcs::navigation::details
