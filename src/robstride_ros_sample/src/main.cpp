#include "motor_ros2/motor_cfg.h"
#include "stdint.h"
#include <atomic>
#include <iostream>
#include <memory>
#include <functional>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <thread>
#include <unistd.h>
#include <vector>

class MotorControlSample : public rclcpp::Node {
public:
  MotorControlSample()
      //初始化ROS2节点名称
      : rclcpp::Node("ankle_motor_interface_node"),
        motor(RobStrideMotor("can0", 0xFD, 0x01, 2)) {
      this->declare_parameter<double>("target_position", 1.57);
      this->declare_parameter<double>("target_velocity", 1.1);
    torque_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "/motor_1/target_torque",10,
      std::bind(&MotorControlSample::torque_callback, this, std::placeholders::_1));

    // 创建发布者：向外广播电机的状态
    state_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/motor_1/state", 10);

    motor.Get_RobStrite_Motor_parameter(0x7005);
    usleep(1000);
    motor.enable_motor();
    usleep(1000);

    worker_thread_ = std::thread(&MotorControlSample::excute_loop, this);
  }

  ~MotorControlSample() {
    
    running_ = false; // 停止线程
    if (worker_thread_.joinable()){
      worker_thread_.join(); // 等待线程结束
    }
    motor.Disenable_Motor(0);
  }


private:
  void torque_callback(const std_msgs::msg::Float64::SharedPtr msg) {
    target_torque_.store(msg->data); 
  }
  void excute_loop() {
    rclcpp::Rate loop_rate(500);

     float position = 1.57f;
     float velocity = 1.1f;
    while (rclcpp::ok() && running_) {
      float current_target_tau = target_torque_.load();
      // 自定义循环逻辑
      // 依次为速度，运控，位置模式, 电流，CSP位置
      float position = static_cast<float>(this->get_parameter("target_position").as_double());
      float velocity = static_cast<float>(this->get_parameter("target_velocity").as_double());
      auto [position_feedback, velocity_feedback, torque, temperature] =
            //motor.send_motion_command(current_target_tau,0.0f, 0.0f, 0.0f, 0.0f);
          //   motor.RobStrite_Motor_PosPP_control(velocity, 0.5f, position);
          //   motor.RobStrite_Motor_Current_control(-0.1);
          //motor.send_velocity_mode_command(1.0f);
           motor.RobStrite_Motor_PosCSP_control(velocity, position);
      std_msgs::msg::Float32MultiArray state_msg;
      state_msg.data = {position_feedback, velocity_feedback, torque, temperature};
      state_pub_->publish(state_msg);

      //std::this_thread::sleep_for(std::chrono::milliseconds(1)); // loop rate
      loop_rate.sleep();
    }
  }

  std::thread worker_thread_;
  std::atomic<bool> running_{true};
  std::atomic<float> target_torque_{0.0f}; 
  RobStrideMotor motor; 
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr torque_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<MotorControlSample>();

  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);

  executor.spin();

  rclcpp::shutdown();

  return 0;
}