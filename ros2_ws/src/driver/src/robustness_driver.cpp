/*
Robustness Driver (robustness_driver):
Reactive closed-loop driver that steers a turtlesim robot around a square
corridor defined by outer_bounds and inner_bounds STL formulas published on
/stl_metrics, while cooperating with safety_supervisor speed scaling and
head-on pull-over commands.

Parameters:
    outer_formula_name (string, default: "outer_bounds") Outer wall STL label.
    inner_formula_name (string, default: "inner_bounds") Inner keep-out STL label.
    direction          (string, default: "CCW")          "CCW" or "CW".
    threshold          (double, default: 1.0)            Buffer trigger threshold.
    turn_angle_deg     (double, default: 40.0)           Turn increment in degrees.
    step_distance      (double, default: 0.45)           Base forward step size.
    min_step_distance  (double, default: 0.10)           Minimum adaptive step.
    max_step_distance  (double, default: 1.50)           Maximum adaptive step.
    forward_speed      (double, default: 2.0)            Linear velocity.
    turn_speed         (double, default: 2.5)            Max angular velocity.
*/

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <turtlesim/msg/pose.hpp>

using namespace std::chrono_literals;

enum class ControlState {
    DRIVING,
    TURNING,
    STEPPING,
    AVOIDING
};

enum class ActiveBound {
    NONE,
    OUTER,
    INNER
};

class RobustnessDriver : public rclcpp::Node {
public:
    RobustnessDriver()
    : Node("robustness_driver"), state_(ControlState::DRIVING), active_bound_(ActiveBound::NONE) {
        outer_formula_name_ = this->declare_parameter<std::string>("outer_formula_name", "outer_bounds");
        inner_formula_name_ = this->declare_parameter<std::string>("inner_formula_name", "inner_bounds");
        direction_          = this->declare_parameter<std::string>("direction", "CCW");
        threshold_          = this->declare_parameter<double>("threshold", 1.0);
        turn_angle_deg_     = this->declare_parameter<double>("turn_angle_deg", 40.0);
        step_distance_      = this->declare_parameter<double>("step_distance", 0.45);
        min_step_distance_  = this->declare_parameter<double>("min_step_distance", 0.10);
        max_step_distance_  = this->declare_parameter<double>("max_step_distance", 1.50);
        robustness_eps_     = this->declare_parameter<double>("robustness_eps", 0.001);
        forward_speed_      = this->declare_parameter<double>("forward_speed", 2.0);
        turn_speed_         = this->declare_parameter<double>("turn_speed", 2.5);
        arc_speed_ratio_    = this->declare_parameter<double>("arc_speed_ratio", 0.15);

        std::transform(direction_.begin(), direction_.end(), direction_.begin(),
            [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        if (direction_ != "CCW" && direction_ != "CW") {
            RCLCPP_WARN(this->get_logger(),
                "Invalid direction '%s' (expected 'CCW' or 'CW'); defaulting to 'CCW'.",
                direction_.c_str());
            direction_ = "CCW";
        }

        current_step_ = step_distance_;

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10,
            [this](const turtlesim::msg::Pose::SharedPtr msg) {
                current_pose_ = *msg;
                has_pose_ = true;
            });

        metrics_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/stl_metrics", rclcpp::QoS(1),
            std::bind(&RobustnessDriver::metrics_callback, this, std::placeholders::_1));

        override_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/manual_override", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                is_manual_ = msg->data;
            });

        speed_scale_sub_ = this->create_subscription<std_msgs::msg::Float64>(
            "/turtle1/speed_scale", 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                if (std::isfinite(msg->data)) {
                    speed_scale_ = std::clamp(msg->data, 0.0, 2.0);
                }
            });

        avoid_offset_sub_ = this->create_subscription<std_msgs::msg::Float64>(
            "/turtle1/avoid_offset", 10,
            [this](const std_msgs::msg::Float64::SharedPtr msg) {
                if (!std::isfinite(msg->data)) {
                    return;
                }
                const double offset = std::clamp(msg->data, -3.0, 3.0);
                avoid_offset_ = offset;

                if (std::abs(offset) > 1e-3 && state_ != ControlState::AVOIDING && has_pose_) {
                    start_pullover(offset);
                    state_ = ControlState::AVOIDING;
                    RCLCPP_INFO(this->get_logger(),
                        "Head-on avoid | Pulling over to (%.2f, %.2f)",
                        avoid_goal_x_, avoid_goal_y_);
                } else if (std::abs(offset) <= 1e-3 && state_ == ControlState::AVOIDING) {
                    current_step_ = step_distance_;
                    active_bound_ = ActiveBound::NONE;
                    state_ = ControlState::DRIVING;
                    RCLCPP_INFO(this->get_logger(),
                        "Pull-over done | Resuming robustness-guided drive");
                }
            });

        timer_ = this->create_wall_timer(20ms, std::bind(&RobustnessDriver::control_loop, this));

        RCLCPP_INFO(this->get_logger(),
            "Robustness Driver ready | outer='%s' inner='%s' dir=%s threshold=%.2f turn=%.1f deg step=%.2f",
            outer_formula_name_.c_str(), inner_formula_name_.c_str(),
            direction_.c_str(), threshold_, turn_angle_deg_, step_distance_);
    }

private:
    static double normalize_angle(double a) {
        while (a > M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    double bound_robustness(ActiveBound bound) const {
        return (bound == ActiveBound::OUTER) ? outer_rob_ : inner_rob_;
    }

    const char* bound_name(ActiveBound bound) const {
        return (bound == ActiveBound::OUTER) ? "outer" : "inner";
    }

    double turn_sign_for(ActiveBound bound) const {
        const bool is_ccw = (direction_ == "CCW");
        if (bound == ActiveBound::OUTER) {
            return is_ccw ? 1.0 : -1.0;   // CCW: left (+), CW: right (-)
        }
        return is_ccw ? -1.0 : 1.0;       // CCW: right (-), CW: left (+)
    }

    void start_pullover(double offset) {
        avoid_hold_theta_ = current_pose_.theta;
        avoid_reached_goal_ = false;

        auto clamped_goal = [&](double angle) {
            return std::make_pair(
                std::clamp(current_pose_.x + offset * std::cos(angle), 1.0, 10.0),
                std::clamp(current_pose_.y + offset * std::sin(angle), 1.0, 10.0)
            );
        };

        // Prefer right-hand pull-over; fall back left if arena wall truncates the move
        auto goal = clamped_goal(avoid_hold_theta_ - M_PI_2);
        if (std::hypot(goal.first - current_pose_.x, goal.second - current_pose_.y) < 0.5 * std::abs(offset)) {
            goal = clamped_goal(avoid_hold_theta_ + M_PI_2);
        }
        avoid_goal_x_ = goal.first;
        avoid_goal_y_ = goal.second;
    }

    void metrics_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        // Layout: [timestamp, est_0, low_0, up_0, est_1, low_1, up_1, ..., latency_ms]
        if (msg->data.size() < 5 || msg->layout.dim.empty()) {
            return;
        }

        for (size_t i = 0; i < msg->layout.dim.size(); ++i) {
            const size_t est_idx = 1 + i * 3;
            if (est_idx >= msg->data.size() - 1) {
                continue;
            }
            const double est = msg->data[est_idx];
            if (!std::isfinite(est)) {
                continue;
            }

            const auto &label = msg->layout.dim[i].label;
            if (label == outer_formula_name_) {
                outer_rob_ = est;
                has_outer_rob_ = true;
            } else if (label == inner_formula_name_) {
                inner_rob_ = est;
                has_inner_rob_ = true;
            }
        }
    }

    void begin_turn(ActiveBound bound, const char* reason) {
        active_bound_ = bound;
        const double sign = turn_sign_for(bound);
        const double turn_rad = sign * (turn_angle_deg_ * M_PI / 180.0);
        target_theta_ = normalize_angle(current_pose_.theta + turn_rad);
        state_ = ControlState::TURNING;

        RCLCPP_INFO(this->get_logger(),
            "[%s] %s=%.3f <= %.2f | Step:%.2f | %s; Turning %s.",
            direction_.c_str(), bound_name(bound), bound_robustness(bound),
            threshold_, current_step_, reason, (sign > 0.0) ? "left" : "right");
    }

    void control_loop() {
        if (!has_pose_ || !has_outer_rob_ || !has_inner_rob_ || is_manual_) {
            return;
        }

        geometry_msgs::msg::Twist twist;

        switch (state_) {
            case ControlState::DRIVING: {
                const bool hit_outer = (outer_rob_ <= threshold_);
                const bool hit_inner = (inner_rob_ <= threshold_);
                if (hit_outer || hit_inner) {
                    current_step_ = step_distance_;
                    const ActiveBound bound =
                        (hit_outer && (!hit_inner || outer_rob_ <= inner_rob_))
                            ? ActiveBound::OUTER
                            : ActiveBound::INNER;
                    begin_turn(bound, "Entered buffer");
                } else {
                    twist.linear.x = forward_speed_;
                }
                break;
            }

            // case ControlState::TURNING: {
            //     const double err = normalize_angle(target_theta_ - current_pose_.theta);
            //     if (std::abs(err) > 0.03) {
            //         twist.angular.z = std::clamp(4.0 * err, -turn_speed_, turn_speed_);
            //     } else {
            //         step_start_x_ = current_pose_.x;
            //         step_start_y_ = current_pose_.y;
            //         step_start_robustness_ = bound_robustness(active_bound_);
            //         state_ = ControlState::STEPPING;
            //     }
            //     break;
            // }

            // Member / parameter (default 0.45)
            // arc_speed_ratio_ = this->declare_parameter<double>("arc_speed_ratio", 0.45);

            case ControlState::TURNING: {
                const double err = normalize_angle(target_theta_ - current_pose_.theta);
                if (std::abs(err) > 0.03) {
                    twist.angular.z = std::clamp(4.0 * err, -turn_speed_, turn_speed_);
                    twist.linear.x  = forward_speed_ * arc_speed_ratio_;
                } else {
                    twist.linear.x = forward_speed_ * arc_speed_ratio_;
                    step_start_x_ = current_pose_.x;
                    step_start_y_ = current_pose_.y;
                    step_start_robustness_ = bound_robustness(active_bound_);
                    state_ = ControlState::STEPPING;
                }
                break;
            }

            case ControlState::STEPPING: {
                const ActiveBound other_bound =
                    (active_bound_ == ActiveBound::OUTER) ? ActiveBound::INNER : ActiveBound::OUTER;
                const double rob = bound_robustness(active_bound_);
                const double other_rob = bound_robustness(other_bound);

                // If we crossed into the opposite boundary while stepping, react to it immediately
                if (other_rob <= threshold_ && (rob > threshold_ || other_rob < rob)) {
                    current_step_ = step_distance_;
                    begin_turn(other_bound, "Crossed opposite buffer");
                    break;
                }

                const double moved = std::hypot(
                    current_pose_.x - step_start_x_,
                    current_pose_.y - step_start_y_);

                if (moved < current_step_ && rob >= step_start_robustness_) {
                    twist.linear.x = forward_speed_;
                } else if (rob > threshold_) {
                    current_step_ = step_distance_;
                    active_bound_ = ActiveBound::NONE;
                    state_ = ControlState::DRIVING;
                    twist.linear.x = forward_speed_;
                    RCLCPP_INFO(this->get_logger(),
                        "Recovered (outer=%.3f, inner=%.3f > %.2f) | Resuming straight drive",
                        outer_rob_, inner_rob_, threshold_);
                } else {
                    if (rob <= step_start_robustness_ && rob < 0.5 * threshold_) {
                        current_step_ = min_step_distance_;
                        begin_turn(active_bound_, "Deep in buffer");
                    } else if (rob < step_start_robustness_) {
                        current_step_ = std::max(min_step_distance_, current_step_ * 0.5);
                        begin_turn(active_bound_, "Robustness decreasing");
                    } else {
                        current_step_ = std::min(max_step_distance_, current_step_ * 3.0);
                        step_start_x_ = current_pose_.x;
                        step_start_y_ = current_pose_.y;
                        step_start_robustness_ = rob;
                        twist.linear.x = forward_speed_;
                        RCLCPP_INFO(this->get_logger(),
                            "[%s] %s=%.3f <= %.2f | Step:%.2f | Robustness increasing; Go straight.",
                            direction_.c_str(), bound_name(active_bound_), rob, threshold_, current_step_);
                    }
                }
                break;
            }

            case ControlState::AVOIDING: {
                if (!avoid_reached_goal_) {
                    const double dx = avoid_goal_x_ - current_pose_.x;
                    const double dy = avoid_goal_y_ - current_pose_.y;
                    const double dist = std::hypot(dx, dy);

                    if (dist > 0.08) {
                        const double target_theta = std::atan2(dy, dx);
                        const double angle_diff = normalize_angle(target_theta - current_pose_.theta);
                        twist.angular.z = std::clamp(4.0 * angle_diff, -turn_speed_, turn_speed_);
                        if (std::fabs(angle_diff) < 0.2) {
                            twist.linear.x = std::min(forward_speed_, std::max(0.3, 2.0 * dist));
                        }
                    } else {
                        avoid_reached_goal_ = true;
                    }
                }

                if (avoid_reached_goal_) {
                    const double heading_diff = normalize_angle(avoid_hold_theta_ - current_pose_.theta);
                    if (std::fabs(heading_diff) > 0.05) {
                        twist.angular.z = std::clamp(4.0 * heading_diff, -turn_speed_, turn_speed_);
                    }
                }

                cmd_pub_->publish(twist);
                return;
            }
        }

        twist.linear.x *= speed_scale_;
        twist.angular.z *= speed_scale_;
        cmd_pub_->publish(twist);
    }

    std::string outer_formula_name_;
    std::string inner_formula_name_;
    std::string direction_;
    double threshold_{1.0};
    double turn_angle_deg_{40.0};
    double step_distance_{0.45};
    double forward_speed_{2.0};
    double turn_speed_{2.5};
    double min_step_distance_{0.10};
    double max_step_distance_{1.50};
    double robustness_eps_{0.001};
    double arc_speed_ratio_{0.15};
    double current_step_{0.45};
    double step_start_robustness_{0.0};

    ControlState state_;
    ActiveBound active_bound_;
    double target_theta_{0.0};
    double step_start_x_{0.0};
    double step_start_y_{0.0};

    double speed_scale_{1.0};
    double avoid_offset_{0.0};
    double avoid_goal_x_{0.0};
    double avoid_goal_y_{0.0};
    double avoid_hold_theta_{0.0};
    bool avoid_reached_goal_{false};

    turtlesim::msg::Pose current_pose_;
    bool has_pose_{false};
    double outer_rob_{0.0};
    double inner_rob_{0.0};
    bool has_outer_rob_{false};
    bool has_inner_rob_{false};
    bool is_manual_{false};

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr override_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_scale_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr avoid_offset_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobustnessDriver>());
    rclcpp::shutdown();
    return 0;
}