/*
Safety Supervisor (safety_supervisor):
Receives STL verdicts and uses them to coordinate robot behavior when potential collisions or unsafe encounters are detected. It analyzes the turtles’ positions and headings to determine which robot should yield, slow down, pause, or pull over. It then publishes speed and avoidance commands to the individual robots, including cooldown periods to allow safe recovery once the conflict clears.


Modes:
    Head-on      - Triggered when both turtles face each other (heading_dot < -0.85,
                   both ahead of the other) and neither has an active avoid_offset.
                   min(i, j) pauses (speed_scale = 0.0 for pause_sec); max(i, j)
                   pulls over (avoid_offset for pullover_sec). Hold timers are not
                   refreshed mid-violation.
    Non-head-on  - Throttles the turtle aimed more directly at the other (|aim_i -
                   aim_j| > 0.2, else max(i, j)) to yield_scale. Refreshes the hold
                   while violated so cooldown_sec runs after clearance. Promotes
                   one-way to Head-on if alignment completes before any pull-over.

Inputs:
    /stl_verdicts         (std_msgs::msg::Float64MultiArray) [t, state_0, ...];
                          topic set by verdicts_topic. Uses layout.dim labels if
                          present, else phi_names. Violated when state < 0.5.
    /turtle{N}/pose       (turtlesim::msg::Pose) Registered for every ID in
                          phi_names and any new safe_<i>_<j> verdict label.

Outputs:
    /turtle{N}/speed_scale  (std_msgs::msg::Float64) 0.0 (pause), yield_scale, or 1.0.
    /turtle{N}/avoid_offset (std_msgs::msg::Float64) avoid_offset (pull-over) or 0.0.

Parameters:
    verdicts_topic (string,   default: "/stl_verdicts") Verdict subscription topic.
    phi_names      (string[], default: ["safe_1_2"])    Pre-registered pairs & label fallback.
    yield_scale    (double,   default: 0.3)             Speed scale for non-head-on yields.
    cooldown_sec   (double,   default: 2.0)             Hold duration for non-head-on yields.
    avoid_offset   (double,   default: 1.0)             Lateral offset sent to max(i, j).
    pause_sec      (double,   default: 1.5)             Head-on pause hold for min(i, j).
    pullover_sec   (double,   default: 3.5)             Head-on pull-over hold for max(i, j).

To launch:
ros2 run ros2_stl_eval safety_supervisor --ros-args \
  -p phi_names:="['safe_1_2', 'safe_1_3', 'safe_2_3']" \
  -p yield_scale:=0.3 \
  -p cooldown_sec:=2.0 \
  -p avoid_offset:=1.0 \
  -p pause_sec:=1.5 \
  -p pullover_sec:=3.5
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

#include <cmath>
#include <turtlesim/msg/pose.hpp>

class SafetySupervisor : public rclcpp::Node
{
public:
    //I. Constructor
    SafetySupervisor()
        : Node("safety_supervisor"),
          pair_pattern_(R"(^safe_(\d+)_(\d+)$)")
    {   
        // 1. Declare Parameters.
        verdicts_topic_ = this->declare_parameter<std::string>("verdicts_topic", "/stl_verdicts");
        phi_names_ = this->declare_parameter<std::vector<std::string>>(
            "phi_names", std::vector<std::string>{"safe_1_2"});
        yield_scale_ = this->declare_parameter<double>("yield_scale", 0.3);
        cooldown_sec_ = this->declare_parameter<double>("cooldown_sec", 2.0);
        avoid_offset_ = this->declare_parameter<double>("avoid_offset", 1.0);
        pause_sec_ = this->declare_parameter<double>("pause_sec", 1.5);
        pullover_sec_ = this->declare_parameter<double>("pullover_sec", 3.5);
        
        // 2. Pre-register publishers for any pairs declared in phi_names.
        for (const auto &name : phi_names_) {
            std::smatch match;
            if (std::regex_match(name, match, pair_pattern_)) {
                int i = std::stoi(match[1].str());
                int j = std::stoi(match[2].str());
                ensure_turtle(i);
                ensure_turtle(j);
            }
        }
        // 3. Verdicts subscription: Listen for /stl_verdicts and route incoming arrays to vericts_callback(). 
        verdicts_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            verdicts_topic_, 10,
            std::bind(&SafetySupervisor::verdicts_callback, this, std::placeholders::_1));

        // 4. 10 Hz timer to release cooldowns smoothly
        cooldown_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&SafetySupervisor::cooldown_callback, this));
        
        // 5. User message that Safety Supervisor is listening.
        RCLCPP_INFO(this->get_logger(),
            "Safety Supervisor listening on %s (yield_scale=%.2f, cooldown=%.1fs)",
            verdicts_topic_.c_str(), yield_scale_, cooldown_sec_);
    }

private:
    // II. Data Structure and Dynamic Registration.
    struct TurtleState {
        // 1. Publishers and Subscribers.
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr avoid_pub;
        rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub;
        turtlesim::msg::Pose pose; 
        bool has_pose{false};
        double current_scale{1.0};
        double last_violation_time{-1e9};
        double current_offset{0.0};
        double last_avoid_time{-1e9};
        double recover_until{-1e9};
        double scale_hold_sec{2.0};
        double avoid_hold_sec{3.5};
    };
    // PairLatch and PairYielder map each formula to a turtle_id and is_head_on so active encounters do not flip roles.  
    struct PairLatch {
        int turtle_id;
        bool is_head_on;
        double hold_scale;
    };

    std::unordered_map<std::string, PairLatch> pair_yielder_;
    // III. Helper Functions 
    // Returns current ROS clock timestamp in seconds.  
    double now_sec() const
    {
        return this->get_clock()->now().seconds();
    }

    /* ensure_turtle initiates a TurtleState entry if an ID hasn't been seen yet creating: 
        turtle{N}/speed_scale, 
        turtle{N}/avoid_offset
        turtle{N}/pose
    */
    
    void ensure_turtle(int turtle_id)
    {
        if (turtles_.find(turtle_id) != turtles_.end()) {
            return;
        }
        const std::string scale_topic = "/turtle" + std::to_string(turtle_id) + "/speed_scale";
        const std::string avoid_topic = "/turtle" + std::to_string(turtle_id) + "/avoid_offset";
        const std::string pose_topic = "/turtle" + std::to_string(turtle_id) + "/pose";

        TurtleState state;
        state.pub = this->create_publisher<std_msgs::msg::Float64>(scale_topic, 10);
        state.avoid_pub = this->create_publisher<std_msgs::msg::Float64>(avoid_topic, 10);
        state.pose_sub = this->create_subscription<turtlesim::msg::Pose>(
            pose_topic, 10,
            [this, turtle_id](const turtlesim::msg::Pose::SharedPtr msg) {
                auto &st = turtles_.at(turtle_id);
                st.pose = *msg;
                st.has_pose = true;
            });

        turtles_.emplace(turtle_id, std::move(state));
        RCLCPP_INFO(this->get_logger(), "Registered turtle%d (%s, %s)",
            turtle_id, scale_topic.c_str(), pose_topic.c_str());
    }

    // is_head_on determine if both turtles are heading towards eachother.
    bool is_head_on(int i, int j) const
    {
        const auto &ti = turtles_.at(i);
        const auto &tj = turtles_.at(j);

        if (!ti.has_pose || !tj.has_pose) {
            return false;
        }

        const double dx = tj.pose.x - ti.pose.x;
        const double dy = tj.pose.y - ti.pose.y;

        const double i_behind = std::cos(ti.pose.theta) * dx + std::sin(ti.pose.theta) * dy;
        const double j_behind = std::cos(tj.pose.theta) * (-dx) + std::sin(tj.pose.theta) * (-dy);

        const double heading_dot =
            std::cos(ti.pose.theta) * std::cos(tj.pose.theta) +
            std::sin(ti.pose.theta) * std::sin(tj.pose.theta);
        // -0.85 = 32 degrees
        return (i_behind > 0.0 && j_behind > 0.0 && heading_dot < -0.85);
    }

    // pick_yielding_turtle decides which turtle yields in a non-head-on encounter (tail chases and corner crossings).
    int pick_yielding_turtle(int i, int j) const
    {
        const auto &ti = turtles_.at(i);
        const auto &tj = turtles_.at(j);
        if (!ti.has_pose || !tj.has_pose) {
            return std::max(i, j);
        }

        const double dx = tj.pose.x - ti.pose.x;
        const double dy = tj.pose.y - ti.pose.y;
        const double dist = std::hypot(dx, dy);
        if (dist < 1e-5) {
            return std::max(i, j);
        }

        const double ux = dx / dist;
        const double uy = dy / dist;

        /* How directly each turtle is aimed at the other: 
            +1 = straight at them, 
             0 = broadside, 
            -1 = moving away*/
        const double aim_i = std::cos(ti.pose.theta) * ux + std::sin(ti.pose.theta) * uy;
        const double aim_j = std::cos(tj.pose.theta) * (-ux) + std::sin(tj.pose.theta) * (-uy);

        // Turtle with higher aim score yields.
        if (std::abs(aim_i - aim_j) > 0.2) {
            return (aim_i > aim_j) ? i : j;
        }
        return std::max(i, j);
    }
    
    // 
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
    
    void set_avoid_offset(int turtle_id, double offset, const std::string &reason)
    {
        auto &st = turtles_.at(turtle_id);
        if (st.current_offset == offset) {
            return;
        }
        std_msgs::msg::Float64 msg;
        msg.data = offset;
        st.avoid_pub->publish(msg);
        st.current_offset = offset;
        RCLCPP_INFO(this->get_logger(), "[turtle%d] avoid_offset -> %.2f (%s)",
            turtle_id, offset, reason.c_str());
    }

    // Resets speed_scale and avoid_offset once hold time is complete.
    void cooldown_callback()
    {
        const double now = now_sec();
        for (auto &[turtle_id, st] : turtles_) {
            if (st.current_scale != 1.0 && (now - st.last_violation_time) >= st.scale_hold_sec) {
                set_scale(turtle_id, 1.0, "pause expired");
            }
            if (st.current_offset != 0.0 && (now - st.last_avoid_time) >= st.avoid_hold_sec) {
                set_avoid_offset(turtle_id, 0.0, "pull-over expired");
                st.recover_until = now + 2.0;
            }
        }
    }
    
    /* IV. Core Decision loop
    Processes every incoming /stl_verdicts vector [t, state_0, state_1, ...] */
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
            ensure_turtle(i);
            ensure_turtle(j);
            
            const double state = msg->data[1 + idx];
            const std::string key = names[idx];

            if (state < 0.5) {  // VIOLATED (0.0)
                const bool i_busy = (turtles_.at(i).current_offset != 0.0) ||
                                    (now < turtles_.at(i).recover_until);
                const bool j_busy = (turtles_.at(j).current_offset != 0.0) ||
                                    (now < turtles_.at(j).recover_until);

                auto it = pair_yielder_.find(key);
                if (it != pair_yielder_.end()) {
                    if (!it->second.is_head_on) {
                        if (is_head_on(i, j) && !i_busy && !j_busy) {
                            if (it->second.turtle_id != std::min(i, j)) {
                                set_scale(it->second.turtle_id, 1.0, key + " promoted to head-on");
                            }
                            pair_yielder_.erase(it);
                        } else {
                            auto &ty = turtles_.at(it->second.turtle_id);
                            ty.last_violation_time = now;
                            set_scale(it->second.turtle_id, it->second.hold_scale, key + " VIOLATED");
                            continue;
                        }
                    } else {
                        continue;
                    }
                }

                if (is_head_on(i, j) && !i_busy && !j_busy) {
                    const int pauser = std::min(i, j);
                    const int mover = std::max(i, j);
                    pair_yielder_[key] = {mover, true, 0.0};

                    auto &tp = turtles_.at(pauser);
                    tp.scale_hold_sec = pause_sec_;
                    tp.last_violation_time = now;
                    set_scale(pauser, 0.0, key + " VIOLATED (head-on pause)");

                    auto &tm = turtles_.at(mover);
                    tm.avoid_hold_sec = pullover_sec_;
                    tm.last_avoid_time = now;
                    set_avoid_offset(mover, avoid_offset_, key + " VIOLATED (head-on pull-over)");
                } else if (i_busy != j_busy) {
                    // One turtle is pulled over or recovering; pause the other upstream
                    const int waiter = i_busy ? j : i;
                    pair_yielder_[key] = {waiter, false, 0.0};

                    auto &tw = turtles_.at(waiter);
                    tw.scale_hold_sec = pause_sec_;
                    tw.last_violation_time = now;
                    set_scale(waiter, 0.0, key + " VIOLATED (wait for pull-over)");
                } else if (!i_busy && !j_busy) {
                    const int yielding_id = pick_yielding_turtle(i, j);
                    pair_yielder_[key] = {yielding_id, false, yield_scale_};

                    auto &ty = turtles_.at(yielding_id);
                    ty.scale_hold_sec = cooldown_sec_;
                    ty.last_violation_time = now;
                    set_scale(yielding_id, yield_scale_, key + " VIOLATED");
                }
            } else {
                pair_yielder_.erase(key);
            }
        }
    }

    std::string verdicts_topic_;
    std::vector<std::string> phi_names_;
    double yield_scale_{0.3};
    double cooldown_sec_{2.0};
    double avoid_offset_{1.0};
    double pause_sec_{1.5};
    double pullover_sec_{3.5};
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