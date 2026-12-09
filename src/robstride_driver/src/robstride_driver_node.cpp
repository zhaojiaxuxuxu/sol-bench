#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <ankle_interfaces/msg/motor_command.hpp>
#include <ankle_interfaces/msg/motor_state.hpp>
#include <motor_ros2/motor_cfg.h>

namespace
{
constexpr std::size_t kMotorCount = 3;

struct MotorRuntime
{
  std::atomic<bool> requested_enable{false};
  std::atomic<bool> actual_enabled{false};
  std::atomic<double> target{0.0};
  std::atomic<int64_t> last_command_time_ns{0};
};
}

class RobstrideDriverNode : public rclcpp::Node
{
public:
  RobstrideDriverNode()
  : Node("robstride_driver_node")
  {
    const std::string can_interface =
      declare_parameter<std::string>("can_interface", "can0");
    const auto master_id = static_cast<uint8_t>(
      declare_parameter<int>("master_id", 0xFD));

    motor_ids_[0] = static_cast<uint8_t>(declare_parameter<int>("motor_1_id", 1));
    motor_ids_[1] = static_cast<uint8_t>(declare_parameter<int>("motor_2_id", 2));
    motor_ids_[2] = static_cast<uint8_t>(declare_parameter<int>("motor_3_id", 3));

    actuator_types_[0] = declare_parameter<int>("motor_1_actuator_type", 2);
    actuator_types_[1] = declare_parameter<int>("motor_2_actuator_type", 2);
    actuator_types_[2] = declare_parameter<int>("motor_3_actuator_type", 2);

    declare_parameter<double>("control_rate_hz", 1000.0);
    declare_parameter<double>("max_velocity", 5.0);
    declare_parameter<double>("max_current", 5.0);
    declare_parameter<double>("command_timeout_ms", 60.0);
    const bool enable_on_start = declare_parameter<bool>("enable_on_start", false);
    const int bench_channel = declare_parameter<int>("bench_channel", 0);
    if (bench_channel < 0 || bench_channel > 3 || (bench_channel && enable_on_start)) {
      throw std::runtime_error("bench_channel must be 0, 1, 2 or 3; bench starts disabled");
    }
    bench_mode_ = bench_channel != 0;

    if (!bench_mode_) {
      validate_motor_ids();
    } else if (motor_ids_[bench_channel - 1] == 0) {
      throw std::runtime_error("selected bench motor ID must be nonzero");
    }

    for (std::size_t i = 0; i < kMotorCount; ++i) {
      if (bench_channel && static_cast<int>(i + 1) != bench_channel) continue;
      motors_[i] = std::make_unique<RobStrideMotor>(
        can_interface, master_id, motor_ids_[i], actuator_types_[i]);
      runtime_[i].requested_enable.store(enable_on_start);
    }

    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    cmd_subs_[0] = create_subscription<ankle_interfaces::msg::MotorCommand>(
      "/ankle/motor_1/cmd", command_qos,
      [this](ankle_interfaces::msg::MotorCommand::SharedPtr msg) {
        command_callback(0, msg);
      });
    cmd_subs_[1] = create_subscription<ankle_interfaces::msg::MotorCommand>(
      "/ankle/motor_2/cmd", command_qos,
      [this](ankle_interfaces::msg::MotorCommand::SharedPtr msg) {
        command_callback(1, msg);
      });
    cmd_subs_[2] = create_subscription<ankle_interfaces::msg::MotorCommand>(
      "/ankle/motor_3/cmd", command_qos,
      [this](ankle_interfaces::msg::MotorCommand::SharedPtr msg) {
        command_callback(2, msg);
      });

    state_pubs_[0] = create_publisher<ankle_interfaces::msg::MotorState>(
      "/ankle/motor_1/state", 10);
    state_pubs_[1] = create_publisher<ankle_interfaces::msg::MotorState>(
      "/ankle/motor_2/state", 10);
    state_pubs_[2] = create_publisher<ankle_interfaces::msg::MotorState>(
      "/ankle/motor_3/state", 10);

    for (std::size_t i = 0; i < kMotorCount; ++i) {
      if (motors_[i]) configure_motor(i, i < 2 ? Speed_control_mode : Elect_control_mode, enable_on_start);
    }

    for (std::size_t i = 0; i < kMotorCount; ++i) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = true;
      declare_parameter<bool>("motor_" + std::to_string(i + 1) + "_configured",
                              configured_[i], descriptor, true);
    }
    running_.store(true);
    worker_thread_ = std::thread(&RobstrideDriverNode::control_loop, this);

    RCLCPP_INFO(
      get_logger(),
      "Driver started; see configuration result for each motor: ID %u velocity, ID %u velocity, ID %u current",
      motor_ids_[0], motor_ids_[1], motor_ids_[2]);
  }

  ~RobstrideDriverNode() override
  {
    running_.store(false);
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }

    for (std::size_t i = 0; i < kMotorCount; ++i) {
      if (!motors_[i]) {
        continue;
      }
      try {
        send_zero_command(i);
        motors_[i]->Disenable_Motor(0);
        runtime_[i].actual_enabled.store(false);
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Failed to disable motor ID %u on shutdown: %s",
          motor_ids_[i], e.what());
      }
    }
  }

private:
  void validate_motor_ids() const
  {
    for (const uint8_t id : motor_ids_) {
      if (id == 0) {
        throw std::runtime_error("Motor IDs must be in the range 1..255");
      }
    }
    if (motor_ids_[0] == motor_ids_[1] || motor_ids_[0] == motor_ids_[2] ||
        motor_ids_[1] == motor_ids_[2]) {
      throw std::runtime_error("motor_1_id, motor_2_id and motor_3_id must be unique");
    }
  }

  void configure_motor(std::size_t index, int control_mode, bool enable_on_start)
  {
    try {
      motors_[index]->Get_RobStrite_Motor_parameter(0x7005);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      motors_[index]->Disenable_Motor(0);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      motors_[index]->Set_RobStrite_Motor_parameter(0x7005, control_mode, Set_mode);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      motors_[index]->Get_RobStrite_Motor_parameter(0x7005);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));

      if (motors_[index]->drw.run_mode.data != control_mode) {
        throw std::runtime_error("motor did not confirm requested run mode (0x7005)");
      }
      if (enable_on_start) {
        motors_[index]->enable_motor();
        runtime_[index].actual_enabled.store(true);
      }

      configured_[index] = true;
      RCLCPP_INFO(
        get_logger(), "Motor ID %u configured in %s mode",
        motor_ids_[index], control_mode == Speed_control_mode ? "velocity" : "current");
    } catch (const std::exception & e) {
      runtime_[index].requested_enable.store(false);
      runtime_[index].actual_enabled.store(false);
      RCLCPP_ERROR(
        get_logger(), "Failed to configure motor ID %u: %s",
        motor_ids_[index], e.what());
    }
  }

  void command_callback(
    std::size_t index,
    const ankle_interfaces::msg::MotorCommand::SharedPtr msg)
  {
    if (!configured_[index]) return;
    if (bench_mode_ && msg->enable) {
      const double age_ms = (now()-rclcpp::Time(msg->header.stamp)).seconds()*1000.;
      if (age_ms < 0 || age_ms > get_parameter("command_timeout_ms").as_double()) {
        runtime_[index].target.store(0.0);
        runtime_[index].requested_enable.store(false);
        return;
      }
    }
    const uint8_t expected_mode = index < 2
      ? ankle_interfaces::msg::MotorCommand::MODE_VELOCITY
      : ankle_interfaces::msg::MotorCommand::MODE_CURRENT;

    if (msg->mode != expected_mode) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Motor ID %u rejected mode %u; expected mode %u",
        motor_ids_[index], msg->mode, expected_mode);
      return;
    }

    const double limit = std::abs(get_parameter(
      index < 2 ? "max_velocity" : "max_current").as_double());
    const double requested_value = index < 2
      ? static_cast<double>(msg->velocity)
      : static_cast<double>(msg->current);
    if (!std::isfinite(requested_value)) {
      runtime_[index].target.store(0.0);
      runtime_[index].requested_enable.store(false);
      return;
    }

    runtime_[index].target.store(std::clamp(requested_value, -limit, limit));
    runtime_[index].requested_enable.store(msg->enable);
    runtime_[index].last_command_time_ns.store(this->now().nanoseconds());
  }

  void update_enable_state(std::size_t index)
  {
    const bool requested = !retry_disable_[index] && runtime_[index].requested_enable.load();
    const bool actual = runtime_[index].actual_enabled.load();
    if (requested == actual) {
      return;
    }

    try {
      if (requested) {
        motors_[index]->enable_motor();
        runtime_[index].actual_enabled.store(true);
      } else {
        send_zero_command(index);
        motors_[index]->Disenable_Motor(0);
        runtime_[index].actual_enabled.store(false);
        retry_disable_[index] = false;
      }
    } catch (const std::exception & e) {
      runtime_[index].requested_enable.store(false);
      runtime_[index].target.store(0.0);
      // An acknowledgement can be lost even after the motor accepted an enable.
      // Treat its state as unknown and retry the disable on the next tick.
      runtime_[index].actual_enabled.store(true);
      retry_disable_[index] = true;
      RCLCPP_ERROR(
        get_logger(), "Motor ID %u enable-state change failed: %s",
        motor_ids_[index], e.what());
    }
  }

  void send_zero_command(std::size_t index)
  {
    if (index < 2) {
      motors_[index]->send_velocity_mode_command_fast(0.0f);
    } else {
      motors_[index]->send_current_mode_command_fast(0.0f);
    }
  }

  void send_control_command(std::size_t index, bool command_fresh)
  {
    const bool enabled = runtime_[index].actual_enabled.load();
    const float target = enabled && command_fresh && !retry_disable_[index] && runtime_[index].requested_enable.load()
      ? static_cast<float>(runtime_[index].target.load())
      : 0.0f;

    if (index < 2) {
      motors_[index]->send_velocity_mode_command_fast(target);
    } else {
      motors_[index]->send_current_mode_command_fast(target);
    }
  }

  void control_loop()
  {
    const double rate_hz = std::max(1.0, get_parameter("control_rate_hz").as_double());
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / rate_hz));
    auto next_time = std::chrono::steady_clock::now() + period;

    while (rclcpp::ok() && running_.load()) {
      const int64_t now_ns = this->now().nanoseconds();
      const double timeout_ms = get_parameter("command_timeout_ms").as_double();

      for (std::size_t i = 0; i < kMotorCount; ++i) {
        if (!configured_[i]) continue;
        const int64_t last_command_ns = runtime_[i].last_command_time_ns.load();
        const bool command_fresh = last_command_ns != 0 &&
          ((now_ns - last_command_ns) / 1000000.0) <= timeout_ms;

        try {
          if (retry_disable_[i]) runtime_[i].requested_enable.store(false);
          if (bench_mode_ && !command_fresh && runtime_[i].actual_enabled.load()) {
            runtime_[i].requested_enable.store(false);
          }
          update_enable_state(i);
          send_control_command(i, command_fresh);
          motors_[i]->drain_status_frames(4);
        } catch (const std::exception & e) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Motor ID %u control error: %s", motor_ids_[i], e.what());
        }

        publish_state(i);
      }

      std::this_thread::sleep_until(next_time);
      next_time += period;
      if (std::chrono::steady_clock::now() - next_time > period) {
        next_time = std::chrono::steady_clock::now() + period;
      }
    }
  }

  void publish_state(std::size_t index)
  {
    ankle_interfaces::msg::MotorState state;
    state.header.stamp = this->now();
    state.position = motors_[index]->position_;
    state.velocity = motors_[index]->velocity_;
    state.torque = motors_[index]->torque_;
    state.temperature = motors_[index]->temperature_;
    state.error_code = motors_[index]->error_code;
    state.pattern = motors_[index]->pattern;
    state.enabled = runtime_[index].actual_enabled.load();
    state_pubs_[index]->publish(state);
  }

  std::array<uint8_t, kMotorCount> motor_ids_{};
  std::array<bool, kMotorCount> configured_{};
  std::array<bool, kMotorCount> retry_disable_{};
  bool bench_mode_{false};
  std::array<int, kMotorCount> actuator_types_{};
  std::array<std::unique_ptr<RobStrideMotor>, kMotorCount> motors_{};
  std::array<MotorRuntime, kMotorCount> runtime_{};

  std::array<rclcpp::Subscription<ankle_interfaces::msg::MotorCommand>::SharedPtr,
    kMotorCount> cmd_subs_{};
  std::array<rclcpp::Publisher<ankle_interfaces::msg::MotorState>::SharedPtr,
    kMotorCount> state_pubs_{};

  std::atomic<bool> running_{false};
  std::thread worker_thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RobstrideDriverNode>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
