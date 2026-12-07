# 控制器发给电机驱动的命令。
# 电机1/2使用速度模式，电机3使用电流模式。

std_msgs/Header header

uint8 MODE_VELOCITY=1
uint8 MODE_TORQUE=2
uint8 MODE_POSITION=3
uint8 MODE_CURRENT=4

# mode 决定下面哪个字段有效。
uint8 mode

# enable=false 时，驱动先发送零目标，再使电机失能。
bool enable

# 速度模式使用 velocity；电流模式使用 current。
float32 velocity
float32 torque
float32 position
float32 current
