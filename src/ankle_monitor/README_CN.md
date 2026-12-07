# Jetson 数据采集、记录与显示

使用 ROS 2 Humble。进入解压出的 `ankle_ros_hs0_humble` 目录，构建：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to ankle_monitor
source install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 launch ankle_monitor record_and_visualize.launch.py port:=/dev/ttyACM0
```

实时图需要桌面会话和 `python3-matplotlib`。先用 `plot:=false` 做采集对照。
启动文件默认开启 STM32、感知、记录和图形，电机驱动默认关闭。
如果原来的 STM32 桥接和感知已运行，使用同一 ROS 环境，在另一终端单独运行 `ros2 run ankle_monitor logger`。
单独打开图形用 `ros2 run ankle_monitor viewer`。

默认保存到主目录：
- `ankle_log_时间.csv`：200 Hz 目标频率，用单调时钟记录实际写入时间。各信号使用最近一次接收值，并保留年龄。感知算法仍为 100 Hz。
- `ankle_log_时间_raw_stm32.csv`：记录记录器收到的每条 STM32 话题消息，保留 MCU 序号、时间戳和 ROS 桥接时间戳。用 MCU 序号检查原始帧缺口。
- 指定路径可用 `csv:=/home/nvidia/Desktop/ankle_run.csv`。请使用新文件名，记录器以独占创建方式避免覆盖旧数据。

用 Ctrl+C 正常结束，等待队列写完。记录器每 5 秒打印累计接收帧数、融合行数和写盘队列丢行。
串口桥日志中的 `host_loss` 和 `bridge_queue_drop` 是每个日志周期的计数。
`fifo(drop/depth/max)` 的首项是 STM32 报告的累计丢包数，比较采集起点和终点的增量。
若 `host_loss` 和 `bridge_queue_drop` 都为零而原始 CSV 仍有帧序号缺口，
再结合写盘队列丢行检查 ROS 传输和订阅端。200 Hz 融合表的 STM32 帧号跳变是降采样的结果，
不可直接用于计算真实丢帧率。
