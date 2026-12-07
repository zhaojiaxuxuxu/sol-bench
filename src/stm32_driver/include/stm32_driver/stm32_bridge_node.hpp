#ifndef STM32_DRIVER__STM32_BRIDGE_NODE_HPP_
#define STM32_DRIVER__STM32_BRIDGE_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/float64.hpp>
#include <ankle_interfaces/msg/ankle_sensor_state.hpp>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <queue>
#include <condition_variable>

// SensorSample 是 Jetson 端内部使用的“已解析传感器样本”。
// 注意：它不是 USB 原始二进制包。USB v4 原始包定义在 stm32_bridge_node.cpp 的 UsbV4Packet。
// 这样拆开的好处是：USB 协议字段可以变化，而 ROS 发布用的数据结构保持清晰。
struct SensorSample {
    uint32_t sequence;              // STM32 包序号，用于主机检测丢包
    uint32_t timestamp_us;          // STM32 微秒时间戳，用于检查 1000Hz 周期
    float imu1_roll;
    float imu1_pitch;
    float imu1_yaw;
    float imu1_acc_x;
    float imu1_acc_y;
    float imu1_acc_z;
    float imu1_gyro_x;
    float imu1_gyro_y;
    float imu1_gyro_z;
    float imu2_roll;
    float imu2_pitch;
    float imu2_yaw;
    float imu2_acc_x;
    float imu2_acc_y;
    float imu2_acc_z;
    float imu2_gyro_x;
    float imu2_gyro_y;
    float imu2_gyro_z;
    double encoder;                 // 编码器角度
    float tension1;                 // 地址 0x01 拉力传感器数据
    float tension2;                 // 地址 0x02 拉力传感器数据
    uint32_t imu1_parse_count;      // STM32 端 IMU1 解析成功次数
    uint32_t imu2_parse_count;      // STM32 端 IMU2 解析成功次数
    uint32_t encoder_parse_count;   // STM32 端编码器解析成功次数
    uint32_t force1_parse_count;    // STM32 端地址 0x01 拉力解析成功次数
    uint32_t force2_parse_count;    // STM32 端地址 0x02 拉力解析成功次数
    uint32_t usb_fifo_drop_count;   // STM32 USB FIFO 满导致丢包的累计次数
    uint32_t usb_submit_ok_count;   // STM32 CDC 提交成功次数
    uint32_t usb_submit_busy_count; // STM32 CDC busy 次数
    uint32_t usb_complete_count;    // STM32 USB 发送完成回调次数
    uint16_t usb_fifo_depth;        // 当前 USB FIFO 深度
    uint16_t usb_fifo_max_depth;    // 启动以来 USB FIFO 最大深度
};

class STM32BridgeNode : public rclcpp::Node
{
public:
    STM32BridgeNode();
    ~STM32BridgeNode();

private:
    bool init_serial_port(const std::string& port_name);

    // serial_read_loop 在独立线程中运行，只负责从 /dev/ttyACM* 读取 USB CDC 字节流并拆包。
    void serial_read_loop();

    // publish_loop 在另一个线程中运行，只负责把解析好的 SensorSample 发布成 ROS topic。
    // 读取和发布解耦后，ROS publish 的开销不会直接阻塞 USB read。
    void publish_loop();

    void publish_data(const SensorSample* pkt);
    void timer_callback();

    int serial_fd_;
    std::atomic<bool> running_;
    std::thread read_thread_;
    std::thread publish_thread_;

    // read 线程和 publish 线程之间的队列。
    // 当前代码限制最大 100 包，发布跟不上时丢旧包保最新包，避免内存无限增长。
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::queue<SensorSample> packet_queue_;

    rclcpp::TimerBase::SharedPtr timer_;

    // 新架构使用的统一传感器状态 topic。
    rclcpp::Publisher<ankle_interfaces::msg::AnkleSensorState>::SharedPtr pub_sensor_state_;

    // 旧调试 topic，保留是为了兼容已有显示/调试工具。
    // 1000Hz 闭环控制建议主要使用 /ankle/sensor_state。
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_imu1_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_imu2_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_encoder_;
    // /stm32/tension 保留为地址 0x01 的兼容别名。
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_tension_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_tension1_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_tension2_;
    uint32_t debug_publish_divider_{10};
};

#endif // STM32_DRIVER__STM32_BRIDGE_NODE_HPP_
