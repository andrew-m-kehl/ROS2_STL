/*
Turtle Driver (turtle_driver):
Open-loop predefined trajectory driver that publishes linear and angular
velocity commands at a fixed timer rate, advancing through timed (linear_x,
angular_z, duration) steps in a continuous loop.

Inputs:
    /turtle1/pose   (turtlesim::msg::Pose) Stored for optional logging/sync.

Outputs:
    /turtle1/cmd_vel (geometry_msgs::msg::Twist) Velocity commands.

Parameters:
    publish_rate (double, default: 20.0)          Command publish rate in Hz.
    path         (string, default: "path1")       Predefined path: "path1", "path2",
                                                  or "back_and_forth".
    mode         (string, default: "predefined")  Declared for launch compatibility.

To launch (turtle1):
ros2 run driver turtle_driver --ros-args \
  -p publish_rate:=20.0 \
  -p path:=path1

To launch (turtle2):
ros2 run driver turtle_driver --ros-args \
  -r __node:=driver2 \
  -r /turtle1/cmd_vel:=/turtle2/cmd_vel \
  -r /turtle1/pose:=/turtle2/pose \
  -p path:=path2
*/

#include <chrono>
#include <numeric>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "turtlesim/msg/pose.hpp"

struct TimedStep {
    double linear_x;
    double angular_z;
    double duration;
};

static const std::vector<TimedStep> PATH1 = {
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
};

static const std::vector<TimedStep> PATH2 = {
    {2.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {2.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
    {1.0, 0.0,  1.5},
    {0.0, 1.57, 0.65},
};

static const std::vector<TimedStep> BACK_AND_FORTH = {
    { 2.0, 0.0, 1.5},
    { 0.0, 0.0, 0.5},
    {-2.0, 0.0, 1.5},
    { 0.0, 0.0, 0.5},
};

class TurtleDriver : public rclcpp::Node {
public:
    TurtleDriver()
    : Node("turtle_driver"),
      step_index_(0),
      loop_count_(0),
      pose_received_(false) {

        this->declare_parameter<double>("publish_rate", 20.0);
        this->declare_parameter<std::string>("path", "path1");
        this->declare_parameter<std::string>("mode", "predefined");

        publish_rate_ = this->get_parameter("publish_rate").as_double();
        if (publish_rate_ <= 0.0) {
            RCLCPP_WARN(this->get_logger(), "publish_rate must be > 0. Defaulting to 20.0 Hz.");
            publish_rate_ = 20.0;
        }

        const std::string path_name = this->get_parameter("path").as_string();
        if (path_name == "path1") {
            path_steps_ = PATH1;
        } else if (path_name == "path2") {
            path_steps_ = PATH2;
        } else if (path_name == "back_and_forth") {
            path_steps_ = BACK_AND_FORTH;
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Unknown path '%s'. Defaulting to 'path1'.", path_name.c_str());
            path_steps_ = PATH1;
        }

        pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10,
            [this](const turtlesim::msg::Pose::SharedPtr msg) {
                current_pose_ = *msg;
                pose_received_ = true;
            });

        step_start_ = this->get_clock()->now();

        const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / publish_rate_));
        timer_ = this->create_wall_timer(period, std::bind(&TurtleDriver::tick, this));

        const double loop_duration = std::accumulate(
            path_steps_.begin(), path_steps_.end(), 0.0,
            [](double sum, const TimedStep &s) { return sum + s.duration; });

        RCLCPP_INFO(this->get_logger(),
            "Turtle driver ready | path=%s | %.0f Hz | loop duration = %.1fs",
            path_name.c_str(), publish_rate_, loop_duration);
    }

private:
    void tick() {
        const double elapsed = (this->get_clock()->now() - step_start_).seconds();

        double lin = path_steps_[step_index_].linear_x;
        double ang = path_steps_[step_index_].angular_z;
        const double dur = path_steps_[step_index_].duration;

        if (elapsed >= dur) {
            step_index_++;
            if (step_index_ >= path_steps_.size()) {
                step_index_ = 0;
                loop_count_++;
                // RCLCPP_INFO(this->get_logger(), "Square loop #%zu complete", loop_count_);
            }

            step_start_ = this->get_clock()->now();
            lin = path_steps_[step_index_].linear_x;
            ang = path_steps_[step_index_].angular_z;

            // RCLCPP_INFO(this->get_logger(),
            //     "Step %zu/%zu | lin=%.1f ang=%.2f",
            //     step_index_ + 1, path_steps_.size(), lin, ang);
        }

        geometry_msgs::msg::Twist twist;
        twist.linear.x = lin;
        twist.angular.z = ang;
        pub_->publish(twist);
    }

    double publish_rate_{20.0};
    std::vector<TimedStep> path_steps_;
    size_t step_index_;
    size_t loop_count_;
    rclcpp::Time step_start_;

    turtlesim::msg::Pose current_pose_;
    bool pose_received_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TurtleDriver>());
    rclcpp::shutdown();
    return 0;
}