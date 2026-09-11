#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <example_interfaces/msg/float32.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <autoaim_msgs/msg/sentry_cmd.hpp>

namespace sentry_decision {

// 内部事件枚举 — 状态机只处理事件，不关心信号来源
enum class Event : uint8_t {
    STOP = 0,
    HOLD_TIMEOUT,
    GOAL_SUCCEEDED,
    GOAL_FAILED,
};

enum class State : uint8_t {
    IDLE = 0,           // 等待开始信号
    NAVIGATING,         // 导航中（前往巡逻点）
    HOLDING,            // 驻守巡逻点
    NAV_HOME,           // 低血量回家
    RESUPPLY,           // 补给中
    DEAD,               // 机器人死亡，等待复活
};

struct PatrolPoint {
    double x, y, yaw;
};

enum class DecisionSourceMode : uint8_t {
    REFEREE = 0,
    STANDALONE,
};

class SentryStateMachine : public rclcpp::Node {
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    explicit SentryStateMachine(const rclcpp::NodeOptions& options);

private:
    // 事件处理（FSM 核心）
    void processEvent(Event event);

    // 输入适配层（映射外部消息到内部事件）
    void sentryCmdCallback(const autoaim_msgs::msg::SentryCmd::SharedPtr msg);
    void debugCmdCallback(const std_msgs::msg::String::SharedPtr msg);
    void evaluateLevelState();
    bool isStandaloneMode() const;

    // Nav2 Action 回调
    void goalResponseCallback(const GoalHandle::SharedPtr& goal_handle);
    void goalResultCallback(const GoalHandle::WrappedResult& result);

    // 导航控制
    void sendNavGoal(const geometry_msgs::msg::PoseStamped& goal);
    void cancelNavGoal();
    void navigateToCurrentPatrolPoint();
    void navigateHome();

    // 驻守计时器
    void holdTimerCallback();
    void holdScanTimerCallback();
    void autoStartTimerCallback();
    void homeStayTimerCallback();

    // 状态输出
    void publishSpin(float speed);
    void publishGimbalActive(bool active);
    void transitionTo(State new_state);
    void enterIdle(bool schedule_auto_start);
    void enterNavigating(bool reset_patrol_index);
    void enterNavHome();
    void enterResupply();
    void enterDead();
    void cancelAllTimers();
    void scheduleAutoStart();
    void scheduleHoldScan();
    void scheduleHomeStay();

    // 工具
    geometry_msgs::msg::PoseStamped makeGoal(double x, double y, double yaw) const;
    static const char* stateToString(State s);

    // ===== 状态 =====
    State state_{State::IDLE};
    GoalHandle::SharedPtr current_goal_handle_;
    bool nav_active_{false};
    int nav_retry_count_{0};

    // 当前电控输入电平（A 语义）
    bool current_start_nav_{false};
    bool current_low_health_{false};
    bool current_resupply_done_{false};
    bool current_die_flag_{false};
    bool standalone_paused_{false};

    // ===== 参数 =====
    PatrolPoint home_point_;
    std::vector<PatrolPoint> patrol_points_;
    size_t current_patrol_index_{0};
    DecisionSourceMode decision_source_mode_{DecisionSourceMode::REFEREE};
    float spin_speed_;
    double hold_duration_;
    double auto_start_delay_;
    double hold_scan_duration_;
    double home_stay_duration_;
    int max_nav_retry_;

    // ===== ROS 接口 =====
    rclcpp::Subscription<autoaim_msgs::msg::SentryCmd>::SharedPtr sentry_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr debug_cmd_sub_;
    rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr cmd_spin_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gimbal_active_pub_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    rclcpp::TimerBase::SharedPtr hold_timer_;
    rclcpp::TimerBase::SharedPtr hold_scan_timer_;
    rclcpp::TimerBase::SharedPtr auto_start_timer_;
    rclcpp::TimerBase::SharedPtr home_stay_timer_;
};

}  // namespace sentry_decision
