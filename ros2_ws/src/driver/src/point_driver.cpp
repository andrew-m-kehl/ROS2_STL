/*
Point Driver: 
A geometric waypoint driver that moves a turtlesim robot sequentially through a list of provided X/Y coordinates, calculating the angles and speed to reach each point. Supports manual override, external speed scaling, and lateral pull-over avoidance with direct resumption to the
active target waypoint.

Modes:
    AUTO     - Steers toward waypoints_[current_waypoint_], scaling linear and angular velocities by speed_scale.
    AVOIDING - Drives laterally to a right-hand pull-over goal (falls back left if [1.0, 10.0] wall clamping leaves < 0.5 * |offset|), realigns
               to its pre-avoidance heading, and holds until avoid_offset == 0.

Inputs:
    Topic: /turtle1/pose -  Subscriber: turtlesim::msg::Pose - Receives the turtlesims current position, orientation and velocity.
      	   /manual_override - Subscriber: std_msgs::msg::Bool - Boolean to determine automation or manual control. 
      	   /turtle1/speed_scale  (std_msgs::msg::Float64) Clamped to [0.0, 2.0]; applied in AUTO.
           /turtle1/avoid_offset (std_msgs::msg::Float64) Clamped to [-3.0, 3.0]; nonzero enters AVOIDING, 0.0 resumes AUTO toward target. 
      
    Parameters: waypoints_x, waypoints_y, max_speed

Outputs:
    Topic: /turtle1/cmd_vel - Publisher: geometry_msgs::msg::Twist - Velocity commands.
     
To launch:
ros2 run driver point_driver --ros-args -p waypoints_x:="[2.0, 8.0, 8.0, 2.0]" 
                                        -p waypoints_y:="[2.0, 2.0, 8.0, 8.0]"
                                        -p max_speed:= 4.0

To launch (turtle2, counter-rotating):
ros2 run driver point_driver --ros-args \
  -r __node:=point_driver_turtle2 \
  -r /turtle1/pose:=/turtle2/pose \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -r /turtle1/speed_scale:=/turtle2/speed_scale \
  -r /turtle1/avoid_offset:=/turtle2/avoid_offset \
  -p waypoints_x:="[2.0, 2.0, 8.0, 8.0]" \
  -p waypoints_y:="[2.0, 8.0, 8.0, 2.0]"
  -p max_speed:= 6.0

*/


#include <algorithm>
#include <cmath>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <turtlesim/msg/pose.hpp>

using namespace std::chrono_literals;

struct Point {
    double x, y;
};

enum class DriverMode {
    AUTO,
    AVOIDING
};

class PointDriver : public rclcpp::Node {
public:
    PointDriver()
    : Node("point_driver"), mode_(DriverMode::AUTO), current_waypoint_(0), is_manual_(false) {

        this->declare_parameter("waypoints_x", std::vector<double>{});
        this->declare_parameter("waypoints_y", std::vector<double>{});
        this->declare_parameter("max_speed", 4.0);

        std::vector<double> wx = this->get_parameter("waypoints_x").as_double_array();
        std::vector<double> wy = this->get_parameter("waypoints_y").as_double_array();
        max_speed_ = this->get_parameter("max_speed").as_double();
        if (max_speed_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "max_speed must be > 0. Defaulting to 4.0.");
            max_speed_ = 4.0;
        }

        for (size_t i = 0; i < wx.size() && i < wy.size(); ++i) {
            waypoints_.push_back({wx[i], wy[i]});
        }

        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        subscriber_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10, std::bind(&PointDriver::pose_callback, this, std::placeholders::_1));

        override_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/manual_override", 10, std::bind(&PointDriver::override_callback, this, std::placeholders::_1));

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

                if (std::abs(offset) > 1e-3 && mode_ == DriverMode::AUTO && pose_received_) {
                    start_pullover(offset);
                    mode_ = DriverMode::AVOIDING;
                    RCLCPP_INFO(this->get_logger(),
                        "Head-on avoid | Pulling over to (%.2f, %.2f)", avoid_goal_.x, avoid_goal_.y);
                } else if (std::abs(offset) <= 1e-3 && mode_ == DriverMode::AVOIDING) {
                    mode_ = DriverMode::AUTO;
                    RCLCPP_INFO(this->get_logger(),
                        "Pull-over done | Continuing to waypoint %zu (%.2f, %.2f)",
                        current_waypoint_,
                        waypoints_.empty() ? 0.0 : waypoints_[current_waypoint_].x,
                        waypoints_.empty() ? 0.0 : waypoints_[current_waypoint_].y);
                }
            });

        // Control loop timer (50 Hz)
        timer_ = this->create_wall_timer(20ms, std::bind(&PointDriver::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Waypoint Driver Started! Waiting for TurtleSim to spawn...");
    }

private:
    DriverMode mode_;
    double speed_scale_{1.0};
    double avoid_offset_{0.0};
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_scale_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr avoid_offset_sub_;

    std::vector<Point> waypoints_;
    size_t current_waypoint_;
    double max_speed_ = 4.0;

    Point avoid_goal_{0.0, 0.0};
    double avoid_hold_theta_{0.0};
    bool avoid_reached_goal_{false};

    turtlesim::msg::Pose current_pose_;
    bool pose_received_ = false;
    bool is_manual_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr subscriber_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr override_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    static double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    void start_pullover(double offset) {
        avoid_hold_theta_ = current_pose_.theta;
        avoid_reached_goal_ = false;

        auto clamped_goal = [&](double angle) {
            return Point{
                std::clamp(current_pose_.x + offset * std::cos(angle), 1.0, 10.0),
                std::clamp(current_pose_.y + offset * std::sin(angle), 1.0, 10.0)
            };
        };

        // Prefer right-hand pull-over; fall back left if wall clamping truncates the move
        Point goal = clamped_goal(avoid_hold_theta_ - M_PI_2);
        if (std::hypot(goal.x - current_pose_.x, goal.y - current_pose_.y) < 0.5 * std::abs(offset)) {
            goal = clamped_goal(avoid_hold_theta_ + M_PI_2);
        }
        avoid_goal_ = goal;
    }

    void override_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        is_manual_ = msg->data;
        if (!is_manual_ && mode_ == DriverMode::AVOIDING && std::abs(avoid_offset_) <= 1e-3) {
            mode_ = DriverMode::AUTO;
        }
    }

    void pose_callback(const turtlesim::msg::Pose::SharedPtr msg) {
        current_pose_ = *msg;
        if (!pose_received_) {
            pose_received_ = true;
            RCLCPP_INFO(this->get_logger(), "TurtleSim connected! Starting path.");
        }
    }

    void control_loop() {
        if (!pose_received_) return;

        // Yield control if manual override is active
        if (is_manual_) return;

        if (mode_ == DriverMode::AVOIDING) {
            auto twist = geometry_msgs::msg::Twist();

            if (!avoid_reached_goal_) {
                const double dx = avoid_goal_.x - current_pose_.x;
                const double dy = avoid_goal_.y - current_pose_.y;
                const double dist = std::hypot(dx, dy);

                if (dist > 0.08) {
                    const double target_theta = std::atan2(dy, dx);
                    const double angle_diff = normalize_angle(target_theta - current_pose_.theta);
                    twist.angular.z = 4.0 * angle_diff;
                    if (std::fabs(angle_diff) < 0.2) {
                        twist.linear.x = std::min(max_speed_, std::max(0.3, 2.0 * dist));
                    }
                } else {
                    avoid_reached_goal_ = true;
                }
            }

            if (avoid_reached_goal_) {
                const double heading_diff = normalize_angle(avoid_hold_theta_ - current_pose_.theta);
                if (std::fabs(heading_diff) > 0.05) {
                    twist.angular.z = 4.0 * heading_diff;
                }
                // Otherwise linear.x = 0 and angular.z = 0: hold parked off-trail
            }

            publisher_->publish(twist);
            return;
        }

        if (waypoints_.empty()) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for waypoints.");
            return;
        }

        Point target = waypoints_[current_waypoint_];
        double dx = target.x - current_pose_.x;
        double dy = target.y - current_pose_.y;
        double distance = std::hypot(dx, dy);

        // If waypoint is reached, advance to next waypoint
        if (distance < 0.1) {
            current_waypoint_ = (current_waypoint_ + 1) % waypoints_.size();
            return;
        }

        double target_theta = std::atan2(dy, dx);
        double angle_diff = normalize_angle(target_theta - current_pose_.theta);

        auto twist = geometry_msgs::msg::Twist();
        twist.angular.z = 4.0 * angle_diff * speed_scale_;

        if (std::fabs(angle_diff) < 0.2) {
            twist.linear.x = std::min(max_speed_, 1.5 * distance) * speed_scale_;
        } else {
            twist.linear.x = 0.0;
        }

        publisher_->publish(twist);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PointDriver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}