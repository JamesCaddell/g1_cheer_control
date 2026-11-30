/*
g1_joy_loco: drive the G1's legs from sensor_msgs/Joy (Xbox pad or the Pi touchscreen joystick).

Goes in UNCW-G1-Humanoid-Robot/src/g1_gestures/src/ and runs on the G1 next to
g1_gesture_control. Arms stay with the gesture controller (/arm_sdk); this node only sends
velocity requests to Unitree's locomotion service (/api/sport/request, api_id 7105).

Joy map (same on the Xbox pad and the touchscreen):
  LB held (buttons[9])     deadman: no LB, no motion
  left stick up/down       forward / back   (axes[1], up = +1)
  left stick left/right    strafe           (axes[0], left = +1; off by default, max_vy = 0)
  right stick left/right   turn             (axes[2], left = +1)
  B (buttons[1])           stop walking now

Safety:
  - Every command carries a short duration (cmd_duration, 0.5 s), so if this node, the network
    or the Pi dies the robot stops by itself.
  - Releasing LB, centring the stick, pressing B or losing Joy for joy_timeout sends stop x3.
  - Blocked while a gesture is running (block_while_gesturing, reads /gesture_state).
  - Requests are published fire-and-forget (like loco_client_test.cpp); LocoClient::Call
    blocks up to 5 s waiting for a reply, which would stall a 10 Hz loop.

Publishes /loco_state (JSON std_msgs/String, every tick) for the GUI and the study bag.
*/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/string.hpp"
#include "unitree_api/msg/request.hpp"

// Same value as ROBOT_API_ID_LOCO_SET_VELOCITY in include/g1/g1_loco_client.hpp
static constexpr int64_t API_LOCO_SET_VELOCITY = 7105;

class JoyLoco : public rclcpp::Node {
 public:
  JoyLoco() : Node("g1_joy_loco") {
    max_vx_ = declare_parameter<double>("max_vx", 0.3);          // m/s forward
    max_vx_back_ = declare_parameter<double>("max_vx_back", 0.2);  // m/s backward
    max_vy_ = declare_parameter<double>("max_vy", 0.0);          // m/s strafe (0 = off)
    max_vyaw_ = declare_parameter<double>("max_vyaw", 0.5);      // rad/s
    deadzone_ = declare_parameter<double>("deadzone", 0.15);
    rate_hz_ = declare_parameter<double>("rate_hz", 10.0);
    cmd_duration_ = declare_parameter<double>("cmd_duration", 0.5);  // s, robot stops after
    joy_timeout_ = declare_parameter<double>("joy_timeout", 0.3);    // s without Joy -> stop
    deadman_button_ = declare_parameter<int>("deadman_button", 9);   // LB
    stop_button_ = declare_parameter<int>("stop_button", 1);         // B
    axis_vx_ = declare_parameter<int>("axis_vx", 1);
    axis_vy_ = declare_parameter<int>("axis_vy", 0);
    axis_vyaw_ = declare_parameter<int>("axis_vyaw", 2);
    block_while_gesturing_ = declare_parameter<bool>("block_while_gesturing", true);

    req_pub_ = create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("/loco_state", 10);

    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
      "joy", 10, [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        joy_ = *msg;
        joy_time_ = now();
        have_joy_ = true;
      });
    gesture_sub_ = create_subscription<std_msgs::msg::String>(
      "/gesture_state", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
        try {
          gesture_busy_ = nlohmann::json::parse(msg->data).value("busy", false);
        } catch (const std::exception &) {
        }
      });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz_),
                               [this]() { Tick(); });
    RCLCPP_INFO(get_logger(), "g1_joy_loco: hold LB to walk. max vx %.2f vy %.2f vyaw %.2f",
                max_vx_, max_vy_, max_vyaw_);
  }

 private:
  // Axis value after deadzone, rescaled so motion starts smoothly at the deadzone edge.
  double Axis(int i) const {
    if (i < 0 || i >= static_cast<int>(joy_.axes.size())) return 0.0;
    const double v = std::clamp(static_cast<double>(joy_.axes[i]), -1.0, 1.0);
    if (std::fabs(v) < deadzone_) return 0.0;
    return std::copysign((std::fabs(v) - deadzone_) / (1.0 - deadzone_), v);
  }

  bool Button(int i) const {
    return i >= 0 && i < static_cast<int>(joy_.buttons.size()) && joy_.buttons[i] == 1;
  }

  void Send(double vx, double vy, double vyaw, double duration) {
    unitree_api::msg::Request req;
    req.header.identity.api_id = API_LOCO_SET_VELOCITY;
    nlohmann::json js;
    js["velocity"] = std::vector<float>{static_cast<float>(vx), static_cast<float>(vy),
                                        static_cast<float>(vyaw)};
    js["duration"] = duration;
    req.parameter = js.dump();
    req_pub_->publish(req);
  }

  void Tick() {
    const bool fresh = have_joy_ && (now() - joy_time_).seconds() < joy_timeout_;
    const bool deadman = fresh && Button(deadman_button_);
    const bool stop_btn = fresh && Button(stop_button_);
    const bool blocked = block_while_gesturing_ && gesture_busy_;

    double vx = 0.0, vy = 0.0, vyaw = 0.0;
    if (deadman && !stop_btn && !blocked) {
      const double fwd = Axis(axis_vx_);
      vx = fwd >= 0.0 ? fwd * max_vx_ : fwd * max_vx_back_;
      vy = Axis(axis_vy_) * max_vy_;
      vyaw = Axis(axis_vyaw_) * max_vyaw_;
    }
    const bool want_move = vx != 0.0 || vy != 0.0 || vyaw != 0.0;

    if (want_move) {
      Send(vx, vy, vyaw, cmd_duration_);
      moving_ = true;
      stops_left_ = 0;
    } else if (moving_) {
      RCLCPP_INFO(get_logger(), "stop (%s)",
                  !fresh ? "joy lost" : stop_btn ? "B" : blocked ? "gesture running"
                  : !deadman ? "LB released" : "stick centred");
      moving_ = false;
      stops_left_ = 3;  // repeat stop: requests are not acknowledged
    }
    if (stops_left_ > 0) {
      Send(0.0, 0.0, 0.0, cmd_duration_);
      stops_left_--;
    }

    nlohmann::json st = {{"enabled", deadman}, {"moving", want_move}, {"blocked", blocked},
                         {"joy_fresh", fresh}, {"vx", vx}, {"vy", vy}, {"vyaw", vyaw}};
    std_msgs::msg::String m;
    m.data = st.dump();
    state_pub_->publish(m);
  }

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr req_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gesture_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  sensor_msgs::msg::Joy joy_;
  rclcpp::Time joy_time_{0, 0, RCL_ROS_TIME};
  bool have_joy_ = false;
  bool gesture_busy_ = false;
  bool moving_ = false;
  int stops_left_ = 0;

  double max_vx_, max_vx_back_, max_vy_, max_vyaw_, deadzone_, rate_hz_, cmd_duration_,
      joy_timeout_;
  int deadman_button_, stop_button_, axis_vx_, axis_vy_, axis_vyaw_;
  bool block_while_gesturing_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JoyLoco>());
  rclcpp::shutdown();
  return 0;
}
