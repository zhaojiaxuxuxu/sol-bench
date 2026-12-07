# robstride_driver 发布的电机反馈状态。

std_msgs/Header header

# 电机反馈的物理量，由底层 RobStride CAN 状态帧解析得到。
float32 position
float32 velocity
float32 torque
float32 temperature

# RobStride 状态字中的错误码和模式/状态标志。
uint8 error_code
uint8 pattern

# 驱动节点认为当前是否处于使能控制状态。
bool enabled
