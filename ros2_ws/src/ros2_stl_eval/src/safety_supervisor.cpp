/*
Safety Supervisor:
Monitors pairwise STL collision-avoidance verdicts (safe_i_j) and throttles
the yielding turtle (higher ID) via /turtleN/speed_scale with a cooldown timer.

Inputs:
    Topic: /stl_verdicts (configurable via verdicts_topic)
           Subscriber: std_msgs::msg::Float64MultiArray [t, state_0, state_1, ...]
    Parameters: verdicts_topic, phi_names, yield_scale, cooldown_sec

Outputs:
    Topics: /turtle{N}/speed_scale (created dynamically per yielding turtle)
            Publisher: std_msgs::msg::Float64 (yield_scale when violated, 1.0 when clear)

To launch:
ros2 run ros2_stl_eval safety_supervisor --ros-args \
  -p phi_names:="['safe_1_2', 'safe_1_3', 'safe_2_3']" \
  -p yield_scale:=0.3 \
  -p cooldown_sec:=2.0
*/

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <chrono>
#include <regex>
#include <string>
#include <unordered_map>
#include <vector>

class SafetySupervisor : public rclcpp::Node
{
public:
    SafetySupervisor()
        : Node("safety_supervisor"),
          pair_pattern_(R"(^safe_(\d+)_(\d+)$)")
    {
        verdicts_topic_ = this->declare_parameter<std::string>("verdicts_topic", "/stl_verdicts");
        phi_names_ = this->declare_parameter<std::vector<std::string>>(
            "phi_names", std::vector<std::string>{"safe_1_2"});
        yield_scale_ = this->declare_parameter<double>("yield_scale", 0.3);
        cooldown_sec_ = this->declare_parameter<double>("cooldown_sec", 2.0);

        // Pre-register publishers for any pairs declared in phi_names
        for (const auto &name : phi_names_) {
            std::smatch match;
            if (std::regex_match(name, match, pair_pattern_)) {
                int i = std::stoi(match[1].str());
                int j = std::stoi(match[2].str());
                ensure_turtle(std::max(i, j));
            }
        }

        verdicts_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            verdicts_topic_, 10,
            std::bind(&SafetySupervisor::verdicts_callback, this, std::placeholders::_1));

        // 10 Hz timer to release cooldowns smoothly
        cooldown_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&SafetySupervisor::cooldown_callback, this));

        RCLCPP_INFO(this->get_logger(),
            "Safety Supervisor listening on %s (yield_scale=%.2f, cooldown=%.1fs)",
            verdicts_topic_.c_str(), yield_scale_, cooldown_sec_);
    }

private:
    struct TurtleState {
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub;
        double current_scale{1.0};
        double last_violation_time{-1e9};
    };

    double now_sec() const
    {
        return this->get_clock()->now().seconds();
    }

    void ensure_turtle(int turtle_id)
    {
        if (turtles_.find(turtle_id) != turtles_.end()) {
            return;
        }
        const std::string topic = "/turtle" + std::to_string(turtle_id) + "/speed_scale";
        TurtleState state;
        state.pub = this->create_publisher<std_msgs::msg::Float64>(topic, 10);
        turtles_.emplace(turtle_id, std::move(state));
        RCLCPP_INFO(this->get_logger(), "Registered speed override publisher: %s", topic.c_str());
    }

    void set_scale(int turtle_id, double scale, const std::string &reason)
    {
        auto &st = turtles_.at(turtle_id);
        if (st.current_scale == scale) {
            return;
        }
        std_msgs::msg::Float64 msg;
        msg.data = scale;
        st.pub->publish(msg);
        st.current_scale = scale;
        RCLCPP_INFO(this->get_logger(), "[turtle%d] speed_scale -> %.2f (%s)",
            turtle_id, scale, reason.c_str());
    }

    void verdicts_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (msg->data.empty()) {
            return;
        }

        // Prefer layout.dim labels if present; otherwise fall back to phi_names_
        std::vector<std::string> names;
        if (!msg->layout.dim.empty()) {
            names.reserve(msg->layout.dim.size());
            for (const auto &dim : msg->layout.dim) {
                names.push_back(dim.label);
            }
        } else {
            names = phi_names_;
        }

        if (msg->data.size() < 1 + names.size()) {
            return;
        }

        const double now = now_sec();

        for (size_t idx = 0; idx < names.size(); ++idx) {
            std::smatch match;
            if (!std::regex_match(names[idx], match, pair_pattern_)) {
                continue;
            }

            const int i = std::stoi(match[1].str());
            const int j = std::stoi(match[2].str());
            const int yielding_id = std::max(i, j);
            ensure_turtle(yielding_id);

            const double state = msg->data[1 + idx];
            if (state < 0.5) {  // VIOLATED (0.0)
                turtles_.at(yielding_id).last_violation_time = now;
                set_scale(yielding_id, yield_scale_, names[idx] + " VIOLATED");
            }
        }
    }

    void cooldown_callback()
    {
        const double now = now_sec();
        for (auto &[turtle_id, st] : turtles_) {
            if (st.current_scale != 1.0 && (now - st.last_violation_time) >= cooldown_sec_) {
                set_scale(turtle_id, 1.0, "cooldown expired");
            }
        }
    }

    std::string verdicts_topic_;
    std::vector<std::string> phi_names_;
    double yield_scale_{0.3};
    double cooldown_sec_{2.0};
    std::regex pair_pattern_;

    std::unordered_map<int, TurtleState> turtles_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr verdicts_sub_;
    rclcpp::TimerBase::SharedPtr cooldown_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetySupervisor>());
    rclcpp::shutdown();
    return 0;
}