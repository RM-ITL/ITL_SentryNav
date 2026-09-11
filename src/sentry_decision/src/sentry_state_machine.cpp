#include "sentry_decision/sentry_state_machine.hpp"

#include "builtin_interfaces/msg/time.hpp"

#include <algorithm>
#include <string>

#include <tf2/utils.h>

namespace sentry_decision {

namespace {

DecisionSourceMode parseDecisionSourceMode(const std::string& mode)
{
    if (mode == "referee") {
        return DecisionSourceMode::REFEREE;
    }
    return DecisionSourceMode::STANDALONE;
}

const char* decisionSourceModeToString(DecisionSourceMode mode)
{
    switch (mode) {
        case DecisionSourceMode::REFEREE:    return "referee";
        case DecisionSourceMode::STANDALONE: return "standalone";
        default:                             return "unknown";
    }
}

}  // namespace

const char* SentryStateMachine::stateToString(State s) {
    switch (s) {
        case State::IDLE:       return "IDLE";
        case State::NAVIGATING: return "NAVIGATING";
        case State::HOLDING:    return "HOLDING";
        case State::NAV_HOME:   return "NAV_HOME";
        case State::RESUPPLY:   return "RESUPPLY";
        case State::DEAD:       return "DEAD";
        default:                return "UNKNOWN";
    }
}

SentryStateMachine::SentryStateMachine(const rclcpp::NodeOptions& options)
    : Node("sentry_decision", options)
{
    // ===== 参数声明与读取 =====
    declare_parameter("decision_source_mode", "standalone");
    declare_parameter("home_point.x", 0.0);
    declare_parameter("home_point.y", 0.0);
    declare_parameter("home_point.yaw", 0.0);
    declare_parameter<std::vector<double>>("patrol_points_x", std::vector<double>{5.0});
    declare_parameter<std::vector<double>>("patrol_points_y", std::vector<double>{0.0});
    declare_parameter<std::vector<double>>("patrol_points_yaw", std::vector<double>{0.0});
    declare_parameter("spin_speed", 6.25);
    declare_parameter("hold_duration", 0.3);
    declare_parameter("auto_start_delay", 3.0);
    declare_parameter("hold_scan_duration", 20.0);
    declare_parameter("home_stay_duration", 10.0);
    declare_parameter("nav_retry_count", 1);

    const auto decision_source_mode_str = get_parameter("decision_source_mode").as_string();
    decision_source_mode_ = parseDecisionSourceMode(decision_source_mode_str);
    if (decision_source_mode_str != "referee" && decision_source_mode_str != "standalone") {
        RCLCPP_WARN(
            get_logger(),
            "未知 decision_source_mode='%s'，回退为 standalone",
            decision_source_mode_str.c_str());
    }

    home_point_.x   = get_parameter("home_point.x").as_double();
    home_point_.y   = get_parameter("home_point.y").as_double();
    home_point_.yaw = get_parameter("home_point.yaw").as_double();

    auto px   = get_parameter("patrol_points_x").as_double_array();
    auto py   = get_parameter("patrol_points_y").as_double_array();
    auto pyaw = get_parameter("patrol_points_yaw").as_double_array();

    const size_t n = std::min({px.size(), py.size(), pyaw.size()});
    if (n == 0 || px.size() != py.size() || py.size() != pyaw.size()) {
        RCLCPP_FATAL(
            get_logger(),
            "巡逻点数组长度不一致或为空! x=%zu y=%zu yaw=%zu",
            px.size(), py.size(), pyaw.size());
        throw std::runtime_error("巡逻点配置错误");
    }
    patrol_points_.resize(n);
    for (size_t i = 0; i < n; ++i) {
        patrol_points_[i] = {px[i], py[i], pyaw[i]};
    }

    spin_speed_ = static_cast<float>(get_parameter("spin_speed").as_double());
    hold_duration_ = get_parameter("hold_duration").as_double();
    auto_start_delay_ = get_parameter("auto_start_delay").as_double();
    hold_scan_duration_ = get_parameter("hold_scan_duration").as_double();
    home_stay_duration_ = get_parameter("home_stay_duration").as_double();
    max_nav_retry_ = get_parameter("nav_retry_count").as_int();

    // ===== ROS 接口 =====
    sentry_cmd_sub_ = create_subscription<autoaim_msgs::msg::SentryCmd>(
        "sentry_cmd", 10,
        std::bind(&SentryStateMachine::sentryCmdCallback, this, std::placeholders::_1));

    debug_cmd_sub_ = create_subscription<std_msgs::msg::String>(
        "decision_cmd", 10,
        std::bind(&SentryStateMachine::debugCmdCallback, this, std::placeholders::_1));

    cmd_spin_pub_ = create_publisher<example_interfaces::msg::Float32>("cmd_spin", 10);
    gimbal_active_pub_ = create_publisher<std_msgs::msg::Bool>("gimbal_active", 10);
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    publishSpin(0.0f);
    publishGimbalActive(false);

    RCLCPP_INFO(get_logger(), "决策状态机启动 — 状态: IDLE");
    RCLCPP_INFO(
        get_logger(), "决策源模式: %s",
        decisionSourceModeToString(decision_source_mode_));
    RCLCPP_INFO(
        get_logger(), "回家点: (%.2f, %.2f, yaw=%.2f)",
        home_point_.x, home_point_.y, home_point_.yaw);
    for (size_t i = 0; i < patrol_points_.size(); ++i) {
        RCLCPP_INFO(
            get_logger(), "巡逻点 %zu: (%.2f, %.2f, yaw=%.2f)",
            i, patrol_points_[i].x, patrol_points_[i].y, patrol_points_[i].yaw);
    }
    RCLCPP_INFO(
        get_logger(),
        "自旋速度: %.2f rad/s, 到点后开启扫描延迟: %.1fs",
        spin_speed_, hold_duration_);
    if (isStandaloneMode()) {
        RCLCPP_INFO(
            get_logger(),
            "standalone 参数: auto_start=%.1fs, hold_scan=%.1fs, home_stay=%.1fs",
            auto_start_delay_, hold_scan_duration_, home_stay_duration_);
        scheduleAutoStart();
    }
}

// ===== 输入适配层 =====

void SentryStateMachine::sentryCmdCallback(const autoaim_msgs::msg::SentryCmd::SharedPtr msg)
{
    if (isStandaloneMode()) {
        return;
    }
    current_start_nav_ = msg->start_nav;
    current_low_health_ = msg->low_health;
    current_resupply_done_ = msg->resupply_done;
    current_die_flag_ = msg->die_flag;
    evaluateLevelState();
}

void SentryStateMachine::debugCmdCallback(const std_msgs::msg::String::SharedPtr msg)
{
    const auto& cmd = msg->data;
    if (cmd == "start") {
        standalone_paused_ = false;
        current_start_nav_ = true;
        current_die_flag_ = false;
        current_low_health_ = false;
        current_resupply_done_ = false;
        if (isStandaloneMode()) {
            enterNavigating(true);
        } else {
            evaluateLevelState();
        }
    } else if (cmd == "low_health") {
        current_low_health_ = true;
        if (isStandaloneMode()) {
            if (state_ != State::DEAD) {
                enterNavHome();
            }
        } else {
            evaluateLevelState();
        }
    } else if (cmd == "resupply_done") {
        current_resupply_done_ = true;
        current_low_health_ = false;
        if (isStandaloneMode()) {
            if (state_ == State::RESUPPLY) {
                enterNavigating(false);
            }
        } else {
            evaluateLevelState();
        }
    } else if (cmd == "stop") {
        standalone_paused_ = true;
        current_start_nav_ = false;
        current_low_health_ = false;
        current_resupply_done_ = false;
        current_die_flag_ = false;
        processEvent(Event::STOP);
    } else if (cmd == "die") {
        current_die_flag_ = true;
        if (isStandaloneMode()) {
            enterDead();
        } else {
            evaluateLevelState();
        }
    } else if (cmd == "revive") {
        current_die_flag_ = false;
        standalone_paused_ = false;
        if (isStandaloneMode()) {
            enterIdle(true);
        } else {
            evaluateLevelState();
        }
    } else {
        RCLCPP_WARN(
            get_logger(),
            "未知调试命令: '%s' (可用: start/low_health/resupply_done/stop/die/revive)",
            cmd.c_str());
    }
}

void SentryStateMachine::evaluateLevelState()
{
    if (isStandaloneMode()) {
        return;
    }

    if (current_die_flag_) {
        enterDead();
        return;
    }

    if (state_ == State::DEAD) {
        enterIdle(false);
    }

    if (current_low_health_) {
        if (state_ != State::NAV_HOME && state_ != State::RESUPPLY) {
            enterNavHome();
        }
        return;
    }

    if (!current_start_nav_) {
        if (state_ != State::IDLE) {
            enterIdle(false);
        }
        return;
    }

    if (state_ == State::RESUPPLY) {
        if (current_resupply_done_) {
            enterNavigating(false);
        }
        return;
    }

    if (state_ == State::IDLE) {
        enterNavigating(true);
    }
}

bool SentryStateMachine::isStandaloneMode() const
{
    return decision_source_mode_ == DecisionSourceMode::STANDALONE;
}

// ===== FSM 核心: 事件处理 =====

void SentryStateMachine::processEvent(Event event)
{
    if (event == Event::STOP) {
        enterIdle(false);
        return;
    }

    switch (state_) {
        case State::IDLE:
            break;

        case State::NAVIGATING:
            if (event == Event::GOAL_SUCCEEDED) {
                nav_retry_count_ = 0;
                transitionTo(State::HOLDING);
                publishSpin(0.0f);
                publishGimbalActive(false);
                cancelAllTimers();
                hold_timer_ = create_wall_timer(
                    std::chrono::duration<double>(hold_duration_),
                    std::bind(&SentryStateMachine::holdTimerCallback, this));
            } else if (event == Event::GOAL_FAILED) {
                if (nav_retry_count_ < max_nav_retry_) {
                    nav_retry_count_++;
                    RCLCPP_WARN(get_logger(), "导航失败，重试第 %d 次", nav_retry_count_);
                    navigateToCurrentPatrolPoint();
                } else {
                    RCLCPP_WARN(get_logger(), "导航失败超过重试次数，跳到下一个巡逻点");
                    nav_retry_count_ = 0;
                    current_patrol_index_ = (current_patrol_index_ + 1) % patrol_points_.size();
                    navigateToCurrentPatrolPoint();
                }
            }
            break;

        case State::HOLDING:
            if (event == Event::HOLD_TIMEOUT) {
                publishSpin(spin_speed_);
                publishGimbalActive(true);
                if (isStandaloneMode()) {
                    scheduleHoldScan();
                }
            }
            break;

        case State::NAV_HOME:
            if (event == Event::GOAL_SUCCEEDED) {
                enterResupply();
                if (!isStandaloneMode()) {
                    evaluateLevelState();
                }
            } else if (event == Event::GOAL_FAILED) {
                RCLCPP_ERROR(get_logger(), "回家导航失败，继续重试");
                enterNavHome();
            }
            break;

        case State::RESUPPLY:
            break;

        case State::DEAD:
            break;
    }
}

// ===== 导航控制 =====

void SentryStateMachine::sendNavGoal(const geometry_msgs::msg::PoseStamped& goal)
{
    if (!nav_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(get_logger(), "Nav2 action server 不可用!");
        return;
    }

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose = goal;

    auto send_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_options.goal_response_callback =
        std::bind(&SentryStateMachine::goalResponseCallback, this, std::placeholders::_1);
    send_options.result_callback =
        std::bind(&SentryStateMachine::goalResultCallback, this, std::placeholders::_1);

    nav_client_->async_send_goal(goal_msg, send_options);
    nav_active_ = true;

    RCLCPP_INFO(get_logger(), "发送导航目标: (%.2f, %.2f)", goal.pose.position.x, goal.pose.position.y);
}

void SentryStateMachine::cancelNavGoal()
{
    if (nav_active_ && current_goal_handle_) {
        nav_client_->async_cancel_goal(current_goal_handle_);
        RCLCPP_INFO(get_logger(), "取消当前导航目标");
    }
    nav_active_ = false;
    current_goal_handle_ = nullptr;
}

void SentryStateMachine::navigateToCurrentPatrolPoint()
{
    const auto& pt = patrol_points_[current_patrol_index_];
    RCLCPP_INFO(get_logger(), "导航到巡逻点 %zu: (%.2f, %.2f)", current_patrol_index_, pt.x, pt.y);
    sendNavGoal(makeGoal(pt.x, pt.y, pt.yaw));
}

void SentryStateMachine::navigateHome()
{
    enterNavHome();
}

// ===== Nav2 Action 回调 =====

void SentryStateMachine::goalResponseCallback(const GoalHandle::SharedPtr& goal_handle)
{
    if (!goal_handle) {
        RCLCPP_WARN(get_logger(), "导航目标被 Nav2 拒绝");
        nav_active_ = false;
        processEvent(Event::GOAL_FAILED);
        return;
    }
    current_goal_handle_ = goal_handle;
}

void SentryStateMachine::goalResultCallback(const GoalHandle::WrappedResult& result)
{
    nav_active_ = false;
    current_goal_handle_ = nullptr;

    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(get_logger(), "导航到达! 状态: %s", stateToString(state_));
        processEvent(Event::GOAL_SUCCEEDED);
    } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
        RCLCPP_INFO(get_logger(), "导航已取消");
        nav_retry_count_ = 0;
    } else {
        RCLCPP_WARN(
            get_logger(), "导航失败 (code=%d), 状态: %s",
            static_cast<int>(result.code), stateToString(state_));
        processEvent(Event::GOAL_FAILED);
    }
}

// ===== 驻守 / standalone 定时器 =====

void SentryStateMachine::holdTimerCallback()
{
    hold_timer_->cancel();
    if (state_ == State::HOLDING) {
        RCLCPP_INFO(get_logger(), "到点稳定完成，开启驻守扫描");
        processEvent(Event::HOLD_TIMEOUT);
    }
}

void SentryStateMachine::holdScanTimerCallback()
{
    hold_scan_timer_->cancel();
    if (isStandaloneMode() && state_ == State::HOLDING) {
        RCLCPP_INFO(get_logger(), "standalone 驻守扫描时间到，自动回家");
        enterNavHome();
    }
}

void SentryStateMachine::autoStartTimerCallback()
{
    auto_start_timer_->cancel();
    if (isStandaloneMode() && !standalone_paused_ && state_ == State::IDLE && !current_die_flag_) {
        RCLCPP_INFO(get_logger(), "standalone 自动出发");
        enterNavigating(true);
    }
}

void SentryStateMachine::homeStayTimerCallback()
{
    home_stay_timer_->cancel();
    if (isStandaloneMode() && !standalone_paused_ && state_ == State::RESUPPLY && !current_die_flag_) {
        RCLCPP_INFO(get_logger(), "standalone 回家等待结束，重新出发");
        enterNavigating(false);
    }
}

// ===== 状态输出 / 模式辅助 =====

void SentryStateMachine::transitionTo(State new_state)
{
    RCLCPP_INFO(get_logger(), "状态切换: %s -> %s",
                stateToString(state_), stateToString(new_state));
    state_ = new_state;
}

void SentryStateMachine::publishSpin(float speed)
{
    auto msg = example_interfaces::msg::Float32();
    msg.data = speed;
    cmd_spin_pub_->publish(msg);
}

void SentryStateMachine::publishGimbalActive(bool active)
{
    auto msg = std_msgs::msg::Bool();
    msg.data = active;
    gimbal_active_pub_->publish(msg);
}

void SentryStateMachine::enterIdle(bool schedule_auto_start)
{
    cancelNavGoal();
    cancelAllTimers();
    publishSpin(0.0f);
    publishGimbalActive(false);
    nav_retry_count_ = 0;
    if (state_ != State::IDLE) {
        transitionTo(State::IDLE);
    }
    if (schedule_auto_start && isStandaloneMode() && !standalone_paused_ && !current_die_flag_) {
        scheduleAutoStart();
    }
}

void SentryStateMachine::enterNavigating(bool reset_patrol_index)
{
    cancelNavGoal();
    cancelAllTimers();
    if (reset_patrol_index) {
        current_patrol_index_ = 0;
    }
    nav_retry_count_ = 0;
    transitionTo(State::NAVIGATING);
    publishSpin(0.0f);
    publishGimbalActive(false);
    navigateToCurrentPatrolPoint();
}

void SentryStateMachine::enterNavHome()
{
    cancelNavGoal();
    cancelAllTimers();
    transitionTo(State::NAV_HOME);
    publishSpin(0.0f);
    publishGimbalActive(false);
    RCLCPP_INFO(get_logger(), "导航回家: (%.2f, %.2f)", home_point_.x, home_point_.y);
    sendNavGoal(makeGoal(home_point_.x, home_point_.y, home_point_.yaw));
}

void SentryStateMachine::enterResupply()
{
    cancelAllTimers();
    transitionTo(State::RESUPPLY);
    publishSpin(0.0f);
    publishGimbalActive(false);
    if (isStandaloneMode()) {
        scheduleHomeStay();
    }
}

void SentryStateMachine::enterDead()
{
    cancelNavGoal();
    cancelAllTimers();
    publishSpin(0.0f);
    publishGimbalActive(false);
    nav_retry_count_ = 0;
    if (state_ != State::DEAD) {
        transitionTo(State::DEAD);
    }
}

void SentryStateMachine::cancelAllTimers()
{
    if (hold_timer_) hold_timer_->cancel();
    if (hold_scan_timer_) hold_scan_timer_->cancel();
    if (auto_start_timer_) auto_start_timer_->cancel();
    if (home_stay_timer_) home_stay_timer_->cancel();
}

void SentryStateMachine::scheduleAutoStart()
{
    if (!isStandaloneMode()) {
        return;
    }
    if (auto_start_timer_) {
        auto_start_timer_->cancel();
    }
    auto_start_timer_ = create_wall_timer(
        std::chrono::duration<double>(auto_start_delay_),
        std::bind(&SentryStateMachine::autoStartTimerCallback, this));
}

void SentryStateMachine::scheduleHoldScan()
{
    if (!isStandaloneMode()) {
        return;
    }
    if (hold_scan_timer_) {
        hold_scan_timer_->cancel();
    }
    hold_scan_timer_ = create_wall_timer(
        std::chrono::duration<double>(hold_scan_duration_),
        std::bind(&SentryStateMachine::holdScanTimerCallback, this));
}

void SentryStateMachine::scheduleHomeStay()
{
    if (!isStandaloneMode()) {
        return;
    }
    if (home_stay_timer_) {
        home_stay_timer_->cancel();
    }
    home_stay_timer_ = create_wall_timer(
        std::chrono::duration<double>(home_stay_duration_),
        std::bind(&SentryStateMachine::homeStayTimerCallback, this));
}

geometry_msgs::msg::PoseStamped SentryStateMachine::makeGoal(
    double x, double y, double yaw) const
{
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = this->now();
    goal.pose.position.x = x;
    goal.pose.position.y = y;
    goal.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    goal.pose.orientation.x = q.x();
    goal.pose.orientation.y = q.y();
    goal.pose.orientation.z = q.z();
    goal.pose.orientation.w = q.w();

    return goal;
}

}  // namespace sentry_decision

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(sentry_decision::SentryStateMachine)
