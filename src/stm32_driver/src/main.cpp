#include "stm32_driver/stm32_bridge_node.hpp"
#include <memory>

int main(int argc, char * argv[])
{
    // 1. 初始化 ROS2 运行环境
    rclcpp::init(argc, argv);
    
    // 2. 实例化我们的串口桥接节点
    auto node = std::make_shared<STM32BridgeNode>();
    if (!rclcpp::ok()) {
        return 1;
    }
    
    // 3. 阻塞自旋，处理 ROS2 的回调
    rclcpp::spin(node);
    
    // 4. 清理退出
    rclcpp::shutdown();
    return 0;
}