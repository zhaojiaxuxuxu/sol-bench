# 五地形 HS=0 模型说明

选择1平地、2上坡、3下坡、4上楼、5下楼；启动示例：

    ros2 launch ankle_perception five_terrain.launch.py terrain_id:=1

默认不启动桥接和电机；若已有桥节点，不要再次启动桥。确认串口后可加 start_bridge:=true port:=/dev/ttyACM0。修改编号需重启感知节点。状态来自 /ankle/gait_state。

五个模型由当前全部周期矩阵生成，按训练数据中Breitman候选相位的环形平均偏移旋转参考矩阵，模型HS偏移设置为零。接受的有效HS候选时 phase_time 与 phase_fused 为0；输出hs_candidate仍表示原始候选，过短候选不会更新有效HS。实际人体HS没有独立真值；上楼偏移来自64个周期中31个单候选，集中度0.665，谨慎核查。每个HS相位确认时刻有采样与判定延迟。

模型使用100Hz、6Hz、周期范围0.8–2.5秒、最近3周期、原100度/秒初始阈值；上楼60度/秒和楼梯启动补充策略未纳入。本次新模型不能沿用旧模型的golden成绩，尚未进行新数据ROS回放、Ubuntu构建或硬件验证。

Ubuntu 构建：在工作空间根目录加载正确ROS 2版本后执行 colcon build --packages-up-to ankle_perception，source install/setup.bash；然后 ros2 run ankle_perception verify_five_hs0 src/ankle_perception/config/five 做合成输入离线检查。五地形导出入口为 tools/export_five_hs0.m，输入当前 all_cycle_models.mat 和输出 config/five。
