# 四种步态相位方法对比

四种方法按同一份 STM32 数据和同一个 5 ms 网格（200 Hz）计算。默认使用平地 HS0 模型。原话题 /ankle/gait_state 仍输出模板基线。新增 /ankle/gait_comparison 同步输出：

- baseline：现有模板基线。原模型按 100 Hz 建模，这里把运行网格、低通系数和 HS 检测跳过样本数调整为 200 Hz；模型没有重训。
- single_imu：普通单层 AO，输入取反后的 IMU1 X 轴角速度（deg/s）除以 100。
- dual_encoder：双层 AO，输入 (encoder - 280) / 20。
- dual_imu：双层 AO，输入同单层 AO。

三种 AO 共用模板基线的 IMU 步态事件。hs_anchor 表示本次事件作为周期锚点，hs_accepted 表示上一个周期通过周期范围检查。每种方法给出 phase、period_s、valid、status、phase_before_hs 和 fit_ms。phase_before_hs 是本次接受的锚点处、对齐前的相位，预热、无上一有效周期或无锚点时可能是 NaN。双层每次在独立线程中将上一完整周期回放 20 遍，拟合期间输出无效。fit_ms 是共享工作线程拟合两路的总耗时。拟合完成后按候选频率推进到当前网格，开始跟踪实时信号。

200 Hz 是有效连续数据段的目标网格。断帧、解析停滞和输入超时会清空算法状态，发布对应的状态。采集是否稳定达到 200 Hz 要用 Jetson 实测，建议核对 sample_time_s 和 comparison_sequence。

## 编译和启动

在一个新工作区解压，进入 ankle_ros_hs0_humble 后执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to ankle_monitor --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 launch ankle_monitor record_and_visualize.launch.py port:=/dev/ttyACM0 terrain_id:=1
```

启动文件默认运行 STM32、四方法感知、CSV 记录和实时绘图，电机驱动默认关闭。无需绘图时加 plot:=false。另开终端加载相同 ROS 环境后可运行 ros2 topic echo /ankle/gait_comparison --once。要检查原来的 100 Hz 运行配置，在 launch 后加 update_rate_hz:=100.0。

主目录会生成融合 CSV、STM32 原始消息 CSV 和逐消息对比 CSV。比较相位和足跟事件时优先用文件名以 _gait_comparison.csv 结尾的表，避免融合表的定时快照错过事件。同一行对应同一比较采样点；若序号跳变，检查 ROS 传输或记录器的 writer queue drops。图表只画当前有效的相位。

## 对照口径

phase 取值为 [0,1)。对比足跟事件时，使用 phase_before_hs 到零相位的最短环形距离。
这个指标衡量与共同锚点的偏差。若要判断真实足跟着地误差，应加同步视频或足底传感器独立标注。
