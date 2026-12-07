# STM32 通过 USB v4 二进制包上传的一整帧传感器状态。
# 控制器只订阅这一条 topic，避免 IMU/编码器/拉力分散在多个 topic 里造成同步困难。

# ROS 接收时间戳，由 Jetson 的 stm32_driver 填入。
std_msgs/Header header

# STM32 固件中的包序号和微秒时间戳，用于检查丢包和 1000Hz 周期。
uint32 sequence
uint32 timestamp_us

# 两个 IMU 的 RPY 欧拉角，单位为 degree。
float32 imu1_roll
float32 imu1_pitch
float32 imu1_yaw
# 三轴加速度，单位为 m/s^2。
float32 imu1_acc_x
float32 imu1_acc_y
float32 imu1_acc_z
# 三轴角速度，单位为 rad/s。
float32 imu1_gyro_x
float32 imu1_gyro_y
float32 imu1_gyro_z

float32 imu2_roll
float32 imu2_pitch
float32 imu2_yaw
float32 imu2_acc_x
float32 imu2_acc_y
float32 imu2_acc_z
float32 imu2_gyro_x
float32 imu2_gyro_y
float32 imu2_gyro_z

# 编码器角度和两路拉力传感器数值。
float64 encoder
# tension 保留为地址 0x01 的兼容别名，旧控制器可以继续使用。
float32 tension
float32 tension1
float32 tension2

# STM32 端各传感器解析成功计数，用于判断某个传感器是否停止更新。
uint32 imu1_parse_count
uint32 imu2_parse_count
uint32 encoder_parse_count
# force_parse_count 保留为地址 0x01 的兼容别名。
uint32 force_parse_count
uint32 force1_parse_count
uint32 force2_parse_count

# STM32 USB 发送队列统计，用于判断固件端是否堵塞/丢包。
uint32 usb_fifo_drop_count
uint32 usb_submit_ok_count
uint32 usb_submit_busy_count
uint32 usb_complete_count
uint16 usb_fifo_depth
uint16 usb_fifo_max_depth
