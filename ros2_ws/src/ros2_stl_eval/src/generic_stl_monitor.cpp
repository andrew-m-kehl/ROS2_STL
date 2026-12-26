/*
Generic STL Monitor:
A real-time Signal Temporal Logic (STL) runtime monitoring node that uses the STLRom engine. Ingests time-stamped telemetry vectors, evaluates multiple STL formulas over sliding lookahead windows, logs benchmark latency statistics, and publishes continuous robustness bounds.

Inputs:
    Topic: /stl_input (configurable via input_topic) - 
    Subscriber: std_msgs::msg::Float64MultiArray - Time-stamped signal vector [t, signal_0, signal_1, ...].

    Parameters: input_topic, metrics_topic, formula_file, signal_names, phi_names, phi_lookaheads, publish_rate, bench_log_interval

Outputs:
    Topic: /stl_metrics (configurable via metrics_topic) - Publisher: std_msgs::msg::Float64MultiArray - Evaluation timestamp, per-formula robustness triplets [estimate, lower_bound, upper_bound], and callback latency in ms.

Parameters:
  Required:
    formula_string / formula_file (str)    Formula string or Path to the .stl formula file.
    signal_names        (str)              Comma-separated names, must match .stl signal declarations.
    formula_name        (str)              Name of the formula to evaluate.
    lookahead_window    (double)           Sliding window in seconds.
  
  Optional (to do):
    input_topic         (str,    default /stl_input)  Topic to subscribe to
    params              (str,    default "")          Inline STL param overrides: "W2=5,W3=3"
    publish_rate        (double, default 0.0)         Hz, 0 = evaluate on every message
    bench_log_interval  (int,    default 500)         Print stats every N evaluations


Launch Example:

ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x, y, v\n is_moving := v[t] > 0.01\n' \
  -p signal_names:="['x', 'y', 'v']" \
  -p phi_names:="['is_moving']" \
  -p phi_lookaheads:="[0.0]"

2 Turtle Launch:
ros2 run ros2_stl_eval generic_stl_monitor --ros-args \
  -p formula_string:=$'signal x1, y1, v1, x2, y2, v2\n safe_1_2 := (x1[t] - x2[t]) * (x1[t] - x2[t]) + (y1[t] - y2[t]) * (y1[t] - y2[t]) > 2.25\n' \
  -p input_topics.turtle1.topic:="/turtle1/stl_input" \
  -p input_topics.turtle1.signal_names:="['x1', 'y1', 'v1']" \
  -p input_topics.turtle2.topic:="/turtle2/stl_input" \
  -p input_topics.turtle2.signal_names:="['x2', 'y2', 'v2']" \
  -p phi_names:="['safe_1_2']" \
  -p phi_lookaheads:="[0.0]"

Multiple formulas can be run simultaneously with the formula file and parameter file. 
Formulas are kept in the formula file:              formulas.stl
Formula Names and lookahead_windows are kept in:    formulas.yaml

Launch Example with formula and parameter file:

ros2 run ros2_stl_eval generic_stl_monitor --ros-args --params-file src/ros2_stl_eval/config/stl_params.yaml \
                                                      -p formula_file:=src/ros2_stl_eval/config/formulas.stl
*/

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "stl_driver.h"

#include <set>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <iomanip> 
#include <sstream>

class GenericSTLMonitor : public rclcpp::Node
{
public:
    // I. Constructor 
    GenericSTLMonitor()
        : Node(
            "stl_monitor_node",
            rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
    {
        // 1. Declare or fetch ROS parameters.
        metrics_topic_ = get_or_declare<std::string>("metrics_topic", "/stl_metrics");
        formula_file_ = get_or_declare<std::string>("formula_file", "");
        formula_string_ = get_or_declare<std::string>("formula_string", "");
        phi_names_ = get_or_declare<std::vector<std::string>>("phi_names", std::vector<std::string>{});
        phi_lookaheads_ = get_or_declare<std::vector<double>>("phi_lookaheads", std::vector<double>{});
        publish_rate_ = get_or_declare<double>("publish_rate", 0.0);
        bench_log_interval_ = get_or_declare<int>("bench_log_interval", 0);

        // 2. Validate parameters.
        if (formula_file_.empty() && formula_string_.empty()) {
            throw std::runtime_error("Either 'formula_file' or 'formula_string' must be provided.");}

        if (phi_names_.empty()) {
            throw std::runtime_error("Parameter 'phi_names' cannot be empty.");}

        if (phi_names_.size() != phi_lookaheads_.size()) {
            throw std::runtime_error("phi_names and phi_lookaheads must have the same length.");}

        if (publish_rate_ < 0.0) {
            throw std::runtime_error("publish_rate cannot be negative.");}

        if (bench_log_interval_ < 0) {
            throw std::runtime_error("bench_log_interval cannot be negative.");}

        for (double lookahead : phi_lookaheads_) {
            if (!std::isfinite(lookahead) || lookahead < 0.0) {
                throw std::runtime_error("All phi_lookaheads must be finite and non-negative.");}}

        max_lookahead_ = *std::max_element(
            phi_lookaheads_.begin(), phi_lookaheads_.end());

        // 3. Initialize STLRom.
        if (!formula_string_.empty()) {
            if (!formula_file_.empty()) {
                RCLCPP_WARN(this->get_logger(),
                    "Both 'formula_string' and 'formula_file' were provided; using inline 'formula_string'.");
            }
            RCLCPP_INFO(this->get_logger(), "Loading STL formulas from inline 'formula_string' parameter.");
            if (!stl_driver_.parse_string(formula_string_)) {
                throw std::runtime_error("STLRom failed to parse inline formula_string.");
            }
            RCLCPP_INFO(this->get_logger(), "Successfully parsed inline STL formula string.");
        } else {
            RCLCPP_INFO(this->get_logger(), "Loading STL formulas from file: %s", formula_file_.c_str());
            if (!stl_driver_.parse_file(formula_file_)) {
                throw std::runtime_error("STLRom failed to parse formula file: " + formula_file_);
            }
            RCLCPP_INFO(this->get_logger(), "Successfully loaded STL formula file.");
        }

        // 4.1 Create publisher and subscriber.
        metrics_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(metrics_topic_, 10);
        
        // 4.2 Queries all nested entries under "input_topics.<name>.signal_names".
        const auto listed = this->list_parameters({"input_topics"}, 3);
        std::set<std::string> source_names;
        const std::string prefix = "input_topics.";

        for (const auto &param_name : listed.names) {
            if (param_name.rfind(prefix, 0) == 0) {
                size_t dot_pos = param_name.find('.', prefix.size());
                if (dot_pos != std::string::npos) {
                    source_names.insert(param_name.substr(prefix.size(), dot_pos - prefix.size()));
                }
            }
        }

        if (source_names.empty()) {
            throw std::runtime_error("No sources found under 'input_topics' parameter.");
        }

        // 4.3 Build subscribers, stores <name> into a string (which automatically sorts sources alphabetically, e.g., turtle1, turtle2, turtle3) and flattens all signal names into signal_names_ for logging.
        signal_names_.clear();
        for (const auto &name : source_names) {
            InputSource src;
            src.name = name;
            src.topic = this->get_parameter(prefix + name + ".topic").as_string();
            src.signal_names = this->get_parameter(prefix + name + ".signal_names").as_string_array();
            src.latest_values.assign(src.signal_names.size(), 0.0);

            const size_t source_idx = sources_.size();
            src.sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(
                src.topic, 10,
                [this, source_idx](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                    this->source_callback(source_idx, msg);
                });

            signal_names_.insert(signal_names_.end(), src.signal_names.begin(), src.signal_names.end());
            sources_.push_back(std::move(src));

            RCLCPP_INFO(this->get_logger(), "Subscribed to source '%s' on topic '%s' (%zu signals)",
                sources_.back().name.c_str(), sources_.back().topic.c_str(),
                sources_.back().signal_names.size());
        }

        // 5. Display configuration
        RCLCPP_INFO(this->get_logger(), "*----------------------------------------*");
        RCLCPP_INFO(this->get_logger(), "Generic STL Monitor initialized");
        RCLCPP_INFO(this->get_logger(), "Input sources: %zu", sources_.size());
        RCLCPP_INFO(this->get_logger(), "Output topic: %s", metrics_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "Formula source: %s",!formula_string_.empty() ? "<inline formula_string>" : formula_file_.c_str());
        RCLCPP_INFO(this->get_logger(), "Number of signals: %zu", signal_names_.size());
        RCLCPP_INFO(this->get_logger(), "Number of formulas: %zu", phi_names_.size());

        for (size_t i = 0; i < phi_names_.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  %s (lookahead: %.2f seconds)", phi_names_[i].c_str(), phi_lookaheads_[i]);
        }

        RCLCPP_INFO(this->get_logger(), "Maximum lookahead: %.2f seconds", max_lookahead_);
        RCLCPP_INFO(this->get_logger(), "*----------------------------------------*");
    }

    // II. Destructor
    ~GenericSTLMonitor() override
    {
        print_final_statistics();
    }

private:
    template <typename T>
    T get_or_declare(const std::string &name, const T &default_value)
    {
        if (!this->has_parameter(name)) {
            return this->declare_parameter<T>(name, default_value);
        }
        return this->get_parameter(name).get_value<T>();
    }
    // III. Data Structures
    struct InputSource {
        std::string name;
        std::string topic;
        std::vector<std::string> signal_names;
        std::vector<double> latest_values;
        bool received{false};
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub;
    };

    std::vector<InputSource> sources_;
    std::string metrics_topic_;
    std::string formula_file_;
    std::vector<std::string> signal_names_;
    std::vector<std::string> phi_names_;
    std::vector<double> phi_lookaheads_;
    double publish_rate_{0.0};
    double max_lookahead_{0.0};
    int bench_log_interval_{0};
    std::string formula_string_;

    // ROS interfaces
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
        input_sub_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
        metrics_pub_;

    // STLRom
    STLRom::STLDriver stl_driver_;

    // Runtime state
    bool received_first_sample_{false};
    double first_timestamp_{0.0};
    double last_timestamp_{0.0};
    size_t sample_count_{0};
    size_t published_count_{0};
    size_t rejected_count_{0};
    std::chrono::steady_clock::time_point last_publish_time_;

    // Benchmark statistics
    double latency_sum_ms_{0.0};
    double latency_min_ms_{std::numeric_limits<double>::max()};
    double latency_max_ms_{0.0};

    // Keep a bounded history to calculate percentiles and standard deviation.
    static constexpr size_t MAX_LATENCY_HISTORY = 100000;

    std::deque<double> latency_history_;

    // IV. Execution Loop; When one input topic publishes: Fetches signal names and adds time and samples to the STL data for these signals.
    void source_callback(size_t source_idx, const std_msgs::msg::Float64MultiArray::SharedPtr msg)       
    {
        const auto callback_start = std::chrono::steady_clock::now();
        auto &src = sources_[source_idx];

        /* 1. Validate this source's message: [local_t, sig_0, sig_1, ...]
        Verifies that msg->data.size() equals src.signal_names.size() + 1 and that every number is finite; otherwise increments rejected_count_ and drops the packet. */
        const size_t expected_size = src.signal_names.size() + 1;
        if (msg->data.size() != expected_size) {
            rejected_count_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "Source '%s': expected %zu values, received %zu.",
                src.name.c_str(), expected_size, msg->data.size());
            return;
        }

        for (double value : msg->data) {
            if (!std::isfinite(value)) {
                rejected_count_++;
                return;
            }
        }

        // 2. Cache latest signal values (skipping index 0, the local timestamp).
        std::copy(msg->data.begin() + 1, msg->data.end(), src.latest_values.begin());
        src.received = true;
        
        // 2.1 Print individual samples (sigN:=tN,xN,yN,vN).
        //--------------------------------------------------
        // std::ostringstream oss;
        // oss << std::fixed << std::setprecision(3) << "sig" << (source_idx + 1) << ":=(";
        // for (size_t i = 0; i < msg->data.size(); ++i) {
        //     if (i > 0) {
        //         oss << ", ";
        //     }
        //     oss << msg->data[i];
        // }
        // oss << ")";
        // RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
        
        
        // 3. Loops over every source until every source has sent at least one valid sample.
        for (const auto &s : sources_) {
            if (!s.received) {
                return;
            }
        }

        // 4. Use monitor's clock for a strictly increasing merged timestamp so STLrom does not receive timestamps that are duplicate or out-of-order.
        const double timestamp = this->get_clock()->now().seconds();
        if (received_first_sample_ && timestamp <= last_timestamp_) {
            rejected_count_++;
            return;
        }

        if (!received_first_sample_) {
            first_timestamp_ = timestamp;
            received_first_sample_ = true;
            RCLCPP_INFO(this->get_logger(), "All %zu sources ready. First merged sample at t = %.6f",
                sources_.size(), timestamp);
        }

        last_timestamp_ = timestamp;
        sample_count_++;

        // 5. Build merged vector: [t, x1, y1, v1, x2, y2, v2, ...]
        std::vector<double> sample;
        sample.reserve(1 + signal_names_.size());
        sample.push_back(timestamp);
        
        
        
        for (const auto &s : sources_) {
            sample.insert(sample.end(), s.latest_values.begin(), s.latest_values.end());
        }
        
        // 5.1 Print Merged Vector (t,x1,y1,v1,x2,y2,v2...)
        //--------------------------------------------------
        // std::ostringstream oss;
        // oss << std::fixed << std::setprecision(3) << "[";
        // for (size_t i = 0; i < sample.size(); ++i) {
        //     if (i > 0) {
        //         oss << ", ";
        //     }
        //     oss << sample[i];
        // }
        // oss << "]";
        // RCLCPP_INFO(this->get_logger(), "Sample: %s", oss.str().c_str());


        // 6. Feed merged sample to STLRom.
        try {
            stl_driver_.add_sample(sample);
        }
        catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "STLRom failed to add sample: %s", e.what());
            return;
        }

        // 7. Lookahead Warmup.
        const double elapsed_time = timestamp - first_timestamp_;
        if (elapsed_time < max_lookahead_) {
            if (sample_count_ == 1 || sample_count_ % 100 == 0) {
                RCLCPP_INFO(this->get_logger(), "Warming up: %.2f / %.2f seconds", elapsed_time, max_lookahead_);
            }
            return;
        }

        // Publication-rate limiting
        const auto now = std::chrono::steady_clock::now();

        if (publish_rate_ > 0.0 && published_count_ > 0) {
            const double elapsed_since_publish =
                std::chrono::duration<double>(now - last_publish_time_).count();

            const double minimum_interval = 1.0 / publish_rate_;
            if (elapsed_since_publish < minimum_interval) {
                return;
            }
        }

        // 8. Evaluate all formulas
        std_msgs::msg::Float64MultiArray output;
        output.data.reserve(2 + phi_names_.size() * 3);
        output.layout.dim.reserve(phi_names_.size()); 
        for (const auto &name : phi_names_) {
            std_msgs::msg::MultiArrayDimension dim;
            dim.label = name;
            dim.size = 3;   // [estimate, lower_bound, upper_bound]
            dim.stride = 3;
            output.layout.dim.push_back(dim);
        }

        // First output value: current timestamp.
        output.data.push_back(timestamp);
        std::vector<std::string> verdicts;

        for (size_t i = 0; i < phi_names_.size(); ++i) {
            const std::string &formula_name = phi_names_[i];
            const double lookahead = phi_lookaheads_[i];

            // Evaluate the formula at the requested lookback time.
            // Example:
            // timestamp = 20 seconds
            // lookahead = 12 seconds
            // evaluation time = 8 seconds

            const double evaluation_time = timestamp - lookahead;
            
            // Query STL driver for each formula, appending estimate, lower and upper to output data.
            try {
                const std::vector<double> robustness =
                    stl_driver_.get_online_rob(
                        formula_name,
                        evaluation_time);

                if (robustness.size() < 3) {
                    RCLCPP_ERROR(this->get_logger(), "Formula '%s' returned fewer than 3 robustness values.", formula_name.c_str());
                    return;
                }

                const double estimate = robustness[0];
                const double lower_bound = robustness[1];
                const double upper_bound = robustness[2];

                // Check the result before publishing.
                if (!std::isfinite(estimate) || !std::isfinite(lower_bound) || !std::isfinite(upper_bound)) {
                    RCLCPP_ERROR(this->get_logger(), "Formula '%s' returned non-finite robustness values.", formula_name.c_str());
                    return;
                }

                // Append: estimate, lower bound, upper bound
                output.data.push_back(estimate);
                output.data.push_back(lower_bound);
                output.data.push_back(upper_bound);

                // Determine verdict.
                std::string verdict;
                if (lower_bound > 0.0) {verdict = "SATISFIED";}
                else if (upper_bound < 0.0) {verdict = "VIOLATED";}
                else {verdict = "UNCERTAIN";}
                verdicts.push_back(verdict);
            }
            catch (const std::exception &e) {
                RCLCPP_ERROR(this->get_logger(), "STLRom evaluation failed for '%s': %s", formula_name.c_str(), e.what());
                return;
            }
        }

        // 9. Calculate and publish callback latency.
        const auto callback_end = std::chrono::steady_clock::now();
        const double latency_ms = std::chrono::duration<double, std::milli>(callback_end - callback_start).count();
        output.data.push_back(latency_ms);

        // 10. Publish metrics
        metrics_pub_->publish(output);
        published_count_++;
        last_publish_time_ = std::chrono::steady_clock::now();

        // 11. Update benchmark statistics
        update_latency_statistics(latency_ms);

        // 12. Periodic benchmark logging
        if (bench_log_interval_ > 0 && published_count_ % static_cast<size_t>(bench_log_interval_) == 0) {
            print_benchmark(timestamp, sample, verdicts, output);
        }
    }

    // Update latency statistics
    void update_latency_statistics(double latency_ms)
    {
        latency_sum_ms_ += latency_ms;
        latency_min_ms_ = std::min(latency_min_ms_, latency_ms);
        latency_max_ms_ = std::max(latency_max_ms_, latency_ms);
        latency_history_.push_back(latency_ms);
        if (latency_history_.size() > MAX_LATENCY_HISTORY) {
            latency_history_.pop_front();
        }
    }

    // Calculate percentile
    double calculate_percentile(
        std::vector<double> values,
        double percentile) const
    {
        if (values.empty()) {
            return 0.0;
        }

        std::sort(values.begin(), values.end());
        const size_t index = static_cast<size_t>(
            std::ceil(percentile * values.size())) - 1;
        return values[std::min(index, values.size() - 1)];
    }

    // Print periodic benchmark
    void print_benchmark(
        double timestamp,
        const std::vector<double> &sample,
        const std::vector<std::string> &verdicts,
        const std_msgs::msg::Float64MultiArray &output)
    {
        std::ostringstream log;
        log << std::fixed << std::setprecision(4);
        log << "[t=" << timestamp << "s] ";
        log << "samples=" << sample_count_;
        // Print input signal values.
        log << " | ";
        for (size_t i = 0; i < signal_names_.size(); ++i) {
            log << signal_names_[i] << "=" << sample[i + 1];
            if (i + 1 < signal_names_.size()) {
                log << " ";
            }
        }

        // Print robustness values and verdicts.
        size_t output_index = 1;
        for (size_t i = 0; i < phi_names_.size(); ++i) {
            const double estimate = output.data[output_index];
            const double lower = output.data[output_index + 1];
            const double upper = output.data[output_index + 2];
            output_index += 3;
            log << " | " << phi_names_[i]
                << "=[est=" << estimate
                << ", low=" << lower
                << ", up=" << upper << "]"
                << " " << verdicts[i];
        }
        log << " | latency=" << output.data.back() << "ms";
        RCLCPP_INFO(this->get_logger(), "%s", log.str().c_str());
    }

    // Print final benchmark statistics
    void print_final_statistics()
    {
        if (published_count_ == 0) {
            RCLCPP_INFO(this->get_logger(), "No STL metrics were published.");
            return;
        }

        const double mean_latency = latency_sum_ms_ / static_cast<double>(published_count_);

        std::vector<double> values(
            latency_history_.begin(),
            latency_history_.end());

        const double p95 = calculate_percentile(values, 0.95);
        const double p99 = calculate_percentile(values, 0.99);
        double variance = 0.0;

        for (double value : values) {
            variance += (value - mean_latency) * (value - mean_latency);
        }

        // The history may be bounded, so use its size for the variance calculation.
        if (!values.empty()) {
            variance /= static_cast<double>(values.size());
        }
        const double stddev = std::sqrt(variance);
        RCLCPP_INFO(this->get_logger(), "*========================================*");
        RCLCPP_INFO(this->get_logger(), "STL Monitor Final Statistics");
        RCLCPP_INFO(this->get_logger(), "Received samples: %zu", sample_count_);
        RCLCPP_INFO(this->get_logger(), "Published metrics: %zu", published_count_);
        RCLCPP_INFO(this->get_logger(), "Rejected samples: %zu", rejected_count_);
        RCLCPP_INFO(this->get_logger(), "Mean latency: %.4f ms", mean_latency);
        RCLCPP_INFO(this->get_logger(), "Min latency: %.4f ms", latency_min_ms_);
        RCLCPP_INFO(this->get_logger(), "Max latency: %.4f ms", latency_max_ms_);
        RCLCPP_INFO(this->get_logger(), "Std deviation: %.4f ms", stddev);
        RCLCPP_INFO(this->get_logger(), "P95 latency: %.4f ms", p95);
        RCLCPP_INFO(this->get_logger(), "P99 latency: %.4f ms", p99);
        RCLCPP_INFO(this->get_logger(), "*========================================*");
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<GenericSTLMonitor>();
        rclcpp::spin(node);
    }
    catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("stl_monitor_node"), "Failed to start STL monitor: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}