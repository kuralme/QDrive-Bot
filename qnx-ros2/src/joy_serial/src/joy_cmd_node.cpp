#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "esp32_serial.h"

using namespace std::chrono_literals;

class JoyCmdNode : public rclcpp::Node {
public:
    JoyCmdNode()
    : Node("joy_cmd_node"),
      running_(true),
      target_vx_(0.0f),
      target_wz_(0.0f),
      prev_reset_pressed_(false) {
        serial_dev_ = this->declare_parameter<std::string>("serial_dev", ESP32_DEFAULT_DEV);
        cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        max_linear_x_ = this->declare_parameter<double>("max_linear_x", 0.35);
        max_angular_z_ = this->declare_parameter<double>("max_angular_z", 1.20);
        deadzone_ = this->declare_parameter<double>("deadzone", 0.08);
        linear_axis_ = this->declare_parameter<int>("linear_axis", 1);      /* Left stick Y */
        angular_axis_ = this->declare_parameter<int>("angular_axis", 0);    /* Left stick X */
        enable_button_ = this->declare_parameter<int>("enable_button", -1); /* -1 = always active */
        reset_button_ = this->declare_parameter<int>("reset_button", 8);    /* BACK/select button */
        joy_timeout_ms_ = this->declare_parameter<int>("joy_timeout_ms", 300);

        if (esp32_serial_init(&serial_) != 0 || esp32_serial_open(&serial_, serial_dev_.c_str()) != 0) {
            RCLCPP_FATAL(this->get_logger(), "Failed to initialize serial port %s", serial_dev_.c_str());
            throw std::runtime_error("Serial open failed");
        }

        last_joy_time_ = this->now();

        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "/joy", 10, std::bind(&JoyCmdNode::on_joy, this, std::placeholders::_1));

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

        /* 20 Hz (50 ms) command loop matching ESP32 500 ms timeout requirement */
        tx_timer_ = this->create_wall_timer(
            50ms, std::bind(&JoyCmdNode::tx_tick, this));

        rx_thread_ = std::thread(&JoyCmdNode::rx_loop, this);

        RCLCPP_INFO(this->get_logger(),
            "Bridging /joy -> %s & %s (vx_max=%.2f m/s, wz_max=%.2f rad/s, deadzone=%.2f)",
            cmd_vel_topic_.c_str(), serial_dev_.c_str(), max_linear_x_, max_angular_z_, deadzone_);
    }

    void shutdown() {
        bool expected = false;
        if (!cleaned_up_.compare_exchange_strong(expected, true)) {
            return;
        }
        running_.store(false);
        if (rclcpp::ok()) {
            (void)esp32_send_velocity(&serial_, 0.0f, 0.0f);
            publish_twist(0.0f, 0.0f);
        }
        esp32_serial_destroy(&serial_);
        if (rx_thread_.joinable() && rx_thread_.get_id() != std::this_thread::get_id()) {
            rx_thread_.join();
        }
    }

    ~JoyCmdNode() override {
        shutdown();
    }

private:
    static double apply_deadzone(double val, double dz) {
        if (std::fabs(val) < dz) {
            return 0.0;
        }
        double sign = (val > 0.0) ? 1.0 : -1.0;
        double scaled = (std::fabs(val) - dz) / (1.0 - dz);
        return sign * std::clamp(scaled, 0.0, 1.0);
    }

    void publish_twist(float vx, float wz) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = static_cast<double>(vx);
        twist.angular.z = static_cast<double>(wz);
        cmd_vel_pub_->publish(twist);
    }

    void on_joy(const sensor_msgs::msg::Joy::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mtx_);
        last_joy_time_ = this->now();

        if (reset_button_ >= 0 && static_cast<size_t>(reset_button_) < msg->buttons.size()) {
            bool pressed = (msg->buttons[reset_button_] != 0);
            if (pressed && !prev_reset_pressed_) {
                if (esp32_send_reset(&serial_) == 0) {
                    RCLCPP_WARN(this->get_logger(), "Sent stall reset command: R\\n");
                }
            }
            prev_reset_pressed_ = pressed;
        }

        if (enable_button_ >= 0 && static_cast<size_t>(enable_button_) < msg->buttons.size()) {
            if (msg->buttons[enable_button_] == 0) {
                target_vx_ = 0.0f;
                target_wz_ = 0.0f;
                return;
            }
        }

        double raw_lin = (linear_axis_ >= 0 && static_cast<size_t>(linear_axis_) < msg->axes.size())
            ? static_cast<double>(msg->axes[linear_axis_]) : 0.0;
        double raw_ang = (angular_axis_ >= 0 && static_cast<size_t>(angular_axis_) < msg->axes.size())
            ? static_cast<double>(msg->axes[angular_axis_]) : 0.0;

        double lin = apply_deadzone(raw_lin, deadzone_);
        double ang = apply_deadzone(raw_ang, deadzone_);

        target_vx_ = static_cast<float>(std::clamp(lin * max_linear_x_, -max_linear_x_, max_linear_x_));
        target_wz_ = static_cast<float>(std::clamp(ang * max_angular_z_, -max_angular_z_, max_angular_z_));
    }

    void tx_tick() {
        float vx = 0.0f;
        float wz = 0.0f;

        {
            std::lock_guard<std::mutex> lock(state_mtx_);
            auto elapsed_ms = (this->now() - last_joy_time_).nanoseconds() / 1000000LL;
            if (elapsed_ms > joy_timeout_ms_) {
                target_vx_ = 0.0f;
                target_wz_ = 0.0f;
            }
            vx = target_vx_;
            wz = target_wz_;
        }

        publish_twist(vx, wz);

        if (esp32_send_velocity(&serial_, vx, wz) != 0) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Failed writing velocity command to %s", serial_dev_.c_str());
        }
    }

    void rx_loop() {
        char line[ESP32_LINE_BUF_SIZE];
        size_t line_len = 0;
        bool discard = false;
        char rx_buf[ESP32_READ_BUF_SIZE];

        while (running_.load() && rclcpp::ok()) {
            ssize_t n = read(serial_.fd, rx_buf, sizeof(rx_buf));
            if (n < 0) {
                if (!running_.load() || !rclcpp::ok() || errno == EBADF) {
                    break;
                }
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                    continue;
                }
                RCLCPP_ERROR(this->get_logger(), "Serial read error: %s", strerror(errno));
                break;
            }
            if (n == 0) {
                continue;
            }

            for (ssize_t i = 0; i < n; ++i) {
                char c = rx_buf[i];
                if (c == '\n') {
                    if (discard) {
                        discard = false;
                        line_len = 0;
                        continue;
                    }
                    if (line_len > 0 && line[line_len - 1] == '\r') {
                        --line_len;
                    }
                    line[line_len] = '\0';
                    if (line_len > 0) {
                        RCLCPP_DEBUG(this->get_logger(), "ESP32: %s", line);
                    }
                    line_len = 0;
                } else if (!discard) {
                    if (line_len < sizeof(line) - 1) {
                        line[line_len++] = c;
                    } else {
                        discard = true;
                        line_len = 0;
                    }
                }
            }
        }
    }

    std::string serial_dev_;
    std::string cmd_vel_topic_;
    double max_linear_x_;
    double max_angular_z_;
    double deadzone_;
    int linear_axis_;
    int angular_axis_;
    int enable_button_;
    int reset_button_;
    int joy_timeout_ms_;

    esp32_serial_t serial_{};
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::TimerBase::SharedPtr tx_timer_;
    std::thread rx_thread_;
    std::atomic<bool> running_;
    std::atomic<bool> cleaned_up_{false};

    std::mutex state_mtx_;
    rclcpp::Time last_joy_time_;
    float target_vx_;
    float target_wz_;
    bool prev_reset_pressed_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<JoyCmdNode>();
        rclcpp::spin(node);
        node->shutdown();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("joy_cmd_node"), "Exception: %s", e.what());
    }
    rclcpp::shutdown();
    return 0;
}