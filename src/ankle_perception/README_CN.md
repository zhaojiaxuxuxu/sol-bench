# MATLAB 相位补偿算法的 ROS 2 移植

日期：2026-11-12。目标是本目录所属的桌面 20261021ZJX(1)/20261021ZJX/ankle_ros，
不是 ankle_ros2_jazzy_share_20261027，也不是 Humble 实战工程。

## 目前完成到哪一步

已新增 C++ 感知包、GaitState 消息、MATLAB 模型导出工具、两个地形的模型、离线对比工具和
独立启动入口。只发布 /ankle/gait_state，没有电机命令发布器。
原 ankle_system.launch.py、PID、驱动和 USB 桥源码均未修改。
已修改的原文件只有 ankle_interfaces/CMakeLists.txt（注册新消息），备份在工程根目录
perception_integration_backup_20261112/。

这套矩阵是“相位对应的传感器状态模板”，不是助力增益矩阵。
当前只完成传感器到相位，尚未实现相位到目标拉力/电流/速度的助力策略。

## 算法与 MATLAB 的对应

- build_phase_compensation_matrix.m 保留离线运行：训练标准化参数、参考模板、初始周期和 HS 相位偏移。
- predict_phase_time_compensated.m 的 estimatePhase → src/gait_estimator.cpp 的 Estimator。
- runBreitmanHs → HsDetector；逐句保留启动跳过6次、峰值环形缓冲、阈值和事件后跳过逻辑，
  包括原脚本 firstMillis-newMillis > 350 的条件，没有擅自“修正”。
- readSensorData → 节点中的 MCU 时间采样与 Preprocessor。所有19通道需有限值。
- 输入 gyro 是 rad/s，转为 degree/s；仅 IMU1 gyro X 取负。
- 100 Hz previous-sample hold；姿态角连续展开；特征6 Hz一阶因果低通。
- HS 输入使用低通前的负X角速度。
- 最近3个有效候选周期均值；有效周期范围0.8～2.0秒。
- 搜索窗口±0.2周期，时间惩罚0.1，三点插值；增益0.5，补偿限幅输入0.1周期。
- E23权重：编码器1，IMU1负X角速度1，IMU2 X角速度0.5，IMU1 Y加速度0.2，其余0。
- 原200点模板由 MATLAB pchip 插值成1000点周期模板后导出，C++不重新实现pchip。
- 置信度 exp(-distance/2)，0.35以上允许补偿；此值不是成功概率。
- future = mod(phase_fused + 0.1 / period, 1)。HS事件是算法候选，尚无独立真值。

在线与离线的明确区别：

1. 原 MATLAB 会预先剔除少于5秒的完整连续段；在线不能预知未来段长，所以按3个有效周期预热，
   不使用未来样本决定是否处理一个段。
2. 原回放先筛选有效行；在线遇非有限值、序号不连续/重复/倒退、时间差超过20ms/为0，
   立即使结果无效并重建状态。无符号差分允许正常32位时间和序号回绕。
3. 在线新增60ms主机接收超时，以及IMU1/IMU2/编码器解析计数60ms不更新的保护。
   解析计数只作为“有无持续更新”线索，不代表已知传感器内部采样时刻。
4. 在线时间 sample_time_s 为当前连续段的MCU相对秒数。不是ROS时间，重建状态后重新计时。
5. 感知订阅深度100，尽量保留1kHz包；仍检测每个序号缺口。掉包频繁会一直预热，
   应修复数据链路，不能无依据放宽规则。
6. 平地/上坡由启动参数人工选定。没有自动地形识别，不会自动混合两个模板。

## 模型文件

config/flat.model 与 uphill.model 包含：100Hz、滤波截止频率、周期范围、初始周期、HS偏移、
匹配参数、mu、scale、权重、1000×19标准化模板。格式定义在 Model::load。
model_manifest.json 保存特征顺序和MATLAB配置，source_sha256.json保存原材料哈希。
不要只替换矩阵而沿用另一套 mu/scale 或 HS 偏移。

tools/export_matlab_model.m 只读原MAT和CSV，输出到指定目录，不运行原脚本的保存/绘图顶层。
它带有当前 MATLAB 本地函数的副本，用于独立生成对比样本；原算法变更后需重新同步这些函数。
当前导出器从 current_phase_configuration.json 读取权重及增益，其余 P 参数固定为当前脚本值；
修改 MATLAB 其他预测参数时，须同步导出器后再生成。仅修改训练模型不会自动更新这些参数。

MATLAB中重新导出示例（按实际电脑路径设置 sourceDir 和 outputDir）：

```matlab
addpath(fullfile(rosWorkspace,'src','ankle_perception','tools'));
export_matlab_model(sourceDir, fullfile(rosWorkspace,'src','ankle_perception','config'));
```

## Ubuntu / ROS 2 构建与查看

先将完整工程复制到目标 Linux 工作空间，进入工作空间根目录，加载实际安装的 ROS 2 环境。
使用与该工程匹配的发行版，不把 Windows 路径复制进 Linux。

```bash
colcon build --packages-up-to ankle_perception
source install/setup.bash
# 默认只启动感知节点，不打开串口；可接已有传感器节点或rosbag回放。
ros2 launch ankle_perception perception_only.launch.py terrain:=flat
# 有硬件、确认串口后，单独启动桥+感知：
ros2 launch ankle_perception perception_only.launch.py terrain:=flat start_bridge:=true port:=/dev/ttyACM0
ros2 topic echo /ankle/gait_state
```

上坡使用 terrain:=uphill；切换模板请重启节点，以清空旧滤波和事件状态。
以上启动入口不启动PID或电机驱动。不要同时启动原 ankle_system.launch.py 来做只读验证，
它包含PID和电机节点；如已有桥节点运行，不要再次打开同一串口。

## 输出消息

- phase_time/state/fused/future 均为[0,1)周期量；相位零点是训练编码器低点，不等于真实HS。
- period_s 为秒；confidence 为启发式分数；correction 为周期单位。
- source_sequence / source_timestamp_us 指用于当前采样点的原包，header为本节点发布时刻。
- time_to_next_hs_s 为算法预测的下一候选剩余秒数，不是承诺的真实HS时刻。
- hs_candidate 只在检测到候选的100Hz更新点为true；不能当作独立验证标签。
- ready 是已有3个有效周期且最近候选年龄不超过1.5T。
- valid 是ready且相位有限；低置信度仍可输出纯时间相位，valid不代表允许电机使能。
- warming_up / tracking / sequence_or_time_gap / nonfinite_input /
  sensor_parse_stalled / sensor_timeout 说明当前状态。
- 未建立相位或失效时数值可为NaN；下游必须先检查valid，不能将NaN用于控制。
- Header与MCU计数不同域，不能直接相减计算端到端延迟。

## 离线对比

test/data/*_golden.csv 由MATLAB estimatePhase生成，用于比较整个留出段；
*_preprocess.csv 独立比较采样后的19通道角度展开和低通。
测试不使用测试段的编码器标签驱动在线相位；训练模板保持固定。

Linux 构建后，在工作空间根目录：

```bash
ros2 run ankle_perception verify_golden src/ankle_perception/config/flat.model src/ankle_perception/test/data/flat_golden.csv src/ankle_perception/test/data/flat_preprocess.csv
ros2 run ankle_perception verify_golden src/ankle_perception/config/uphill.model src/ankle_perception/test/data/uphill_golden.csv src/ankle_perception/test/data/uphill_preprocess.csv
```

这是两个层次的数值对比，不等于完整ROS节点的端到端回放。ROS采样队列、计数看门狗、实际延迟和
串口重连还需要Linux环境测试。Windows离线结果见 validation/验证记录.md。

## 下一阶段

1. 在Linux完成上述构建和离线工具检查。
2. 用rosbag只回放传感器，核对100Hz输出、断档重置、超时无效、CPU负载和延迟。
3. 接真实传感器只读观察；核对安装位置、轴向、gyro单位、编码器标定及解析计数更新频率。
4. 同步视频/足底参考验证HS和相位，而非用算法自己评分自己。
5. 确认机构映射和助力需求后，另加相位→目标拉力策略以及带时间戳/超时的目标接口。
   现有PID仅从target_tension参数读取目标，没有新增的动态目标订阅。
   原PID新鲜数据路径会enable=true，原驱动命令超时置零不等于失能，必须另行处理。

本次未连接硬件、未烧录、未实际运行ROS节点。源码检查和数值复现不能替代硬件验证。

## 本次固定的模型版本

工作期间原模型MAT发生外部更新，最终使用test/source_inputs下固定的模型、脚本及JSON副本。
最终哈希见config/source_sha256.json，初始哈希见validation/initial_source_sha256.json。
可用export_matlab_model(固定副本目录, 输出config目录, 原CSV目录)复现；不需要改写原模型。
