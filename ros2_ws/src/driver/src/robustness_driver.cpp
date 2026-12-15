/*
Robustness Driver (robustness_driver):
Reactive closed-loop driver that steers a turtlesim robot using live STL
robustness values published on /stl_metrics while cooperating with
safety_supervisor speed scaling and head-on pull-over commands.

Inputs:
    /stl_metrics          (std_msgs::msg::Float64MultiArray) [t, est, low, up, ..., latency]
    /turtle1/pose         (turtlesim::msg::Pose)             Current robot pose.
    /manual_override      (std_msgs::msg::Bool)              true yields cmd_vel; false resumes.
    /turtle1/speed_scale  (std_msgs::msg::Float64)           Clamped to [0.0, 2.0].
    /turtle1/avoid_offset (std_msgs::msg::Float64)           Nonzero triggers lateral pull-over.

Outputs:
    /turtle1/cmd_vel      (geometry_msgs::msg::Twist)        Velocity commands.

Launch:
ros2 run driver robustness_driver --ros-args \
    -p formula_name:= 'in_bounds_1',
    -p threshold:= 1.0,
    -p turn_angle_deg:= 30.0,
    -p step_distance:= 0.45,
    -p forward_speed:= 2.0,
    -p turn_speed:= 2.0

*/

#include <algorithm>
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

class RobustnessDriver : public rclcpp::Node {
public:
    RobustnessDriver()
    : Node("robustness_driver"), state_(ControlState::DRIVING) {
        formula_name_   = this->declare_parameter<std::string>("formula_name", "in_bounds");
        threshold_      = this->declare_parameter<double>("threshold", 1.0);
        turn_angle_deg_ = this->declare_parameter<double>("turn_angle_deg", 80.0);
        step_distance_  = this->declare_parameter<double>("step_distance", 0.45);
        forward_speed_  = this->declare_parameter<double>("forward_speed", 2.0);
        turn_speed_     = this->declare_parameter<double>("turn_speed", 2.5);

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);

        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10,
            [this](const turtlesim::msg::Pose::SharedPtr msg) {
                current_pose_ = *msg;
                has_pose_ = true;
            });

        metrics_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/stl_metrics", 10,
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
                    state_ = ControlState::DRIVING;
                    RCLCPP_INFO(this->get_logger(),
                        "Pull-over done | Resuming robustness-guided drive");
                }
            });

        timer_ = this->create_wall_timer(20ms, std::bind(&RobustnessDriver::control_loop, this));

        RCLCPP_INFO(this->get_logger(),
            "Robustness Driver ready | formula='%s' threshold=%.2f turn=%.1f deg step=%.2f",
            formula_name_.c_str(), threshold_, turn_angle_deg_, step_distance_);
    }

private:
    static double normalize_angle(double a) {
        while (a > M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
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
        // Layout: [timestamp, est_0, low_0, up_0, ..., latency_ms]
        if (msg->data.size() < 5) {
            return;
        }

        size_t formula_idx = 0;
        bool found = msg->layout.dim.empty();
        for (size_t i = 0; i < msg->layout.dim.size(); ++i) {
            if (msg->layout.dim[i].label == formula_name_) {
                formula_idx = i;
                found = true;
                break;
            }
        }

        const size_t est_idx = 1 + formula_idx * 3;
        if (!found || est_idx >= msg->data.size() - 1) {
            return;
        }

        const double est = msg->data[est_idx];
        if (std::isfinite(est)) {
            robustness_ = est;
            has_robustness_ = true;
        }
    }

    void begin_left_turn() {
        const double turn_rad = turn_angle_deg_ * M_PI / 180.0;
        target_theta_ = normalize_angle(current_pose_.theta + turn_rad);
        state_ = ControlState::TURNING;
        RCLCPP_INFO(this->get_logger(),
            "Robustness=%.3f <= %.2f | Turning left %.1f deg (target=%.2f rad)",
            robustness_, threshold_, turn_angle_deg_, target_theta_);
    }

    void control_loop() {
        if (!has_pose_ || !has_robustness_ || is_manual_) {
            return;
        }

        geometry_msgs::msg::Twist twist;

        switch (state_) {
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
                    // Otherwise hold stationary off-track until avoid_offset == 0.0
                }

                cmd_pub_->publish(twist);
                return;
            }

            case ControlState::DRIVING: {
                if (robustness_ <= threshold_) {
                    begin_left_turn();
                } else {
                    twist.linear.x = forward_speed_;
                }
                break;
            }

            case ControlState::TURNING: {
                const double err = normalize_angle(target_theta_ - current_pose_.theta);
                if (std::abs(err) > 0.03) {
                    twist.angular.z = std::clamp(4.0 * err, -turn_speed_, turn_speed_);
                } else {
                    step_start_x_ = current_pose_.x;
                    step_start_y_ = current_pose_.y;
                    state_ = ControlState::STEPPING;
                }
                break;
            }

            case ControlState::STEPPING: {
                const double moved = std::hypot(
                    current_pose_.x - step_start_x_,
                    current_pose_.y - step_start_y_);

                if (moved < step_distance_) {
                    twist.linear.x = forward_speed_;
                } else if (robustness_ <= threshold_) {
                    begin_left_turn();
                } else {
                    state_ = ControlState::DRIVING;
                    twist.linear.x = forward_speed_;
                    RCLCPP_INFO(this->get_logger(),
                        "Robustness recovered (%.3f > %.2f) | Resuming straight drive",
                        robustness_, threshold_);
                }
                break;
            }
        }

        twist.linear.x *= speed_scale_;
        twist.angular.z *= speed_scale_;
        cmd_pub_->publish(twist);
    }

    std::string formula_name_;
    double threshold_{1.0};
    double turn_angle_deg_{80.0};
    double step_distance_{0.45};
    double forward_speed_{2.0};
    double turn_speed_{2.5};

    ControlState state_;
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
    double robustness_{0.0};
    bool has_robustness_{false};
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