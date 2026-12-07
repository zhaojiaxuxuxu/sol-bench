#include "stm32_driver/stm32_bridge_node.hpp"
#include <algorithm>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <sched.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <rclcpp/qos.hpp>

namespace
{
constexpr uint8_t USB_PACKET_HEADER_0 = 0xAA;
constexpr uint8_t USB_PACKET_HEADER_1 = 0x55;
constexpr uint8_t USB_PACKET_TAIL_0 = 0x55;
constexpr uint8_t USB_PACKET_TAIL_1 = 0xAA;
constexpr uint8_t USB_PROTOCOL_VERSION = 4;

#pragma pack(push, 1)
// UsbV4Packet 必须和 STM32 固件里的 RobotDataPacket_t 字节布局完全一致。
// 这里用 pack(1) 和 static_assert(142) 防止 C++ 编译器自动 padding。
struct UsbV4Packet
{
    uint8_t header[2];
    uint8_t protocol_version;
    uint8_t reserved;

    uint32_t sequence;
    uint32_t timestamp_us;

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

    double encoder;
    float tension1;
    float tension2;

    uint32_t imu1_parse_count;
    uint32_t imu2_parse_count;
    uint32_t encoder_parse_count;
    uint32_t force1_parse_count;
    uint32_t force2_parse_count;

    uint32_t usb_fifo_drop_count;
    uint32_t usb_submit_ok_count;
    uint32_t usb_submit_busy_count;
    uint32_t usb_complete_count;
    uint16_t usb_fifo_depth;
    uint16_t usb_fifo_max_depth;

    uint8_t tail[2];
};
#pragma pack(pop)

static_assert(sizeof(UsbV4Packet) == 142, "STM32 USB v4 packet must be 142 bytes");

std::atomic<uint32_t> g_usb_lost_packets{0};
std::atomic<uint32_t> g_usb_bad_frames{0};
std::atomic<uint32_t> g_bridge_queue_drops{0};
std::atomic<uint32_t> g_host_packet_count{0};
std::atomic<uint64_t> g_usb_dt_sum_us{0};
std::atomic<uint32_t> g_usb_dt_samples{0};
std::atomic<uint32_t> g_usb_dt_min_us{std::numeric_limits<uint32_t>::max()};
std::atomic<uint32_t> g_usb_dt_max_us{0};
std::atomic<uint32_t> g_mcu_imu1_parse_count{0};
std::atomic<uint32_t> g_mcu_imu2_parse_count{0};
std::atomic<uint32_t> g_mcu_encoder_parse_count{0};
std::atomic<uint32_t> g_mcu_force1_parse_count{0};
std::atomic<uint32_t> g_mcu_force2_parse_count{0};
std::atomic<uint32_t> g_mcu_usb_fifo_drop_count{0};
std::atomic<uint32_t> g_mcu_usb_submit_ok_count{0};
std::atomic<uint32_t> g_mcu_usb_submit_busy_count{0};
std::atomic<uint32_t> g_mcu_usb_complete_count{0};
std::atomic<uint32_t> g_mcu_usb_fifo_depth{0};
std::atomic<uint32_t> g_mcu_usb_fifo_max_depth{0};
std::atomic<uint32_t> g_ros_publish_count{0};
std::atomic<uint32_t> g_ros_publish_gap_max_us{0};

void update_atomic_min(std::atomic<uint32_t>& value, uint32_t sample)
{
    uint32_t current = value.load(std::memory_order_relaxed);
    while (sample < current &&
           !value.compare_exchange_weak(current, sample, std::memory_order_relaxed)) {
    }
}

void update_atomic_max(std::atomic<uint32_t>& value, uint32_t sample)
{
    uint32_t current = value.load(std::memory_order_relaxed);
    while (sample > current &&
           !value.compare_exchange_weak(current, sample, std::memory_order_relaxed)) {
    }
}

bool is_valid_usb_v4_packet(const UsbV4Packet& pkt)
{
    return pkt.header[0] == USB_PACKET_HEADER_0 &&
           pkt.header[1] == USB_PACKET_HEADER_1 &&
           pkt.protocol_version == USB_PROTOCOL_VERSION &&
           pkt.tail[0] == USB_PACKET_TAIL_0 &&
           pkt.tail[1] == USB_PACKET_TAIL_1;
}

// 把 Linux tty 配成 raw binary 模式。
// 如果不关闭 IXON/ICRNL 等终端处理，二进制包中的 0x11/0x13/0x0D 可能被系统吞掉或转换。
bool configure_usb_cdc_port(int fd)
{
    struct termios options;
    if (tcgetattr(fd, &options) != 0) {
        return false;
    }

    cfsetispeed(&options, B921600);
    cfsetospeed(&options, B921600);

    options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP |
                         INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
    options.c_oflag &= ~OPOST;
    options.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    options.c_cflag &= ~(CSIZE | PARENB);
    options.c_cflag |= (CS8 | CLOCAL | CREAD);
    options.c_cflag &= ~CSTOPB;
#ifdef CRTSCTS
    options.c_cflag &= ~CRTSCTS;
#endif

    options.c_cc[VMIN] = 1;
    options.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &options) != 0) {
        return false;
    }

    return tcflush(fd, TCIOFLUSH) == 0;
}

// 把 USB 原始包转换成 ROS 发布线程使用的内部样本。
// 这一步只做字段搬运，不做控制计算。
SensorSample to_sensor_sample(const UsbV4Packet& usb_pkt)
{
    SensorSample pkt{};
    pkt.sequence = usb_pkt.sequence;
    pkt.timestamp_us = usb_pkt.timestamp_us;
    pkt.imu1_roll = usb_pkt.imu1_roll;
    pkt.imu1_pitch = usb_pkt.imu1_pitch;
    pkt.imu1_yaw = usb_pkt.imu1_yaw;
    pkt.imu1_acc_x = usb_pkt.imu1_acc_x;
    pkt.imu1_acc_y = usb_pkt.imu1_acc_y;
    pkt.imu1_acc_z = usb_pkt.imu1_acc_z;
    pkt.imu1_gyro_x = usb_pkt.imu1_gyro_x;
    pkt.imu1_gyro_y = usb_pkt.imu1_gyro_y;
    pkt.imu1_gyro_z = usb_pkt.imu1_gyro_z;
    pkt.imu2_roll = usb_pkt.imu2_roll;
    pkt.imu2_pitch = usb_pkt.imu2_pitch;
    pkt.imu2_yaw = usb_pkt.imu2_yaw;
    pkt.imu2_acc_x = usb_pkt.imu2_acc_x;
    pkt.imu2_acc_y = usb_pkt.imu2_acc_y;
    pkt.imu2_acc_z = usb_pkt.imu2_acc_z;
    pkt.imu2_gyro_x = usb_pkt.imu2_gyro_x;
    pkt.imu2_gyro_y = usb_pkt.imu2_gyro_y;
    pkt.imu2_gyro_z = usb_pkt.imu2_gyro_z;
    pkt.encoder = usb_pkt.encoder;
    pkt.tension1 = usb_pkt.tension1;
    pkt.tension2 = usb_pkt.tension2;
    pkt.imu1_parse_count = usb_pkt.imu1_parse_count;
    pkt.imu2_parse_count = usb_pkt.imu2_parse_count;
    pkt.encoder_parse_count = usb_pkt.encoder_parse_count;
    pkt.force1_parse_count = usb_pkt.force1_parse_count;
    pkt.force2_parse_count = usb_pkt.force2_parse_count;
    pkt.usb_fifo_drop_count = usb_pkt.usb_fifo_drop_count;
    pkt.usb_submit_ok_count = usb_pkt.usb_submit_ok_count;
    pkt.usb_submit_busy_count = usb_pkt.usb_submit_busy_count;
    pkt.usb_complete_count = usb_pkt.usb_complete_count;
    pkt.usb_fifo_depth = usb_pkt.usb_fifo_depth;
    pkt.usb_fifo_max_depth = usb_pkt.usb_fifo_max_depth;
    return pkt;
}
}

STM32BridgeNode::STM32BridgeNode() : Node("stm32_bridge_node"), serial_fd_(-1), running_(true)
{
    this->declare_parameter<std::string>("port", "/dev/ttyACM0");
    this->declare_parameter<int>("debug_publish_divider", 10);
    std::string port_name = this->get_parameter("port").as_string();
    const int debug_publish_divider =
        this->get_parameter("debug_publish_divider").as_int();
    debug_publish_divider_ = static_cast<uint32_t>(std::max(1, debug_publish_divider));

    rclcpp::SensorDataQoS control_qos;
    control_qos.keep_last(128);
    rclcpp::SensorDataQoS debug_qos;
    debug_qos.keep_last(1);

    pub_sensor_state_ = this->create_publisher<ankle_interfaces::msg::AnkleSensorState>("/ankle/sensor_state", control_qos);
    pub_imu1_ = this->create_publisher<geometry_msgs::msg::Vector3>("/stm32/imu1_rpy", debug_qos);
    pub_imu2_ = this->create_publisher<geometry_msgs::msg::Vector3>("/stm32/imu2_rpy", debug_qos);
    pub_encoder_ = this->create_publisher<std_msgs::msg::Float64>("/stm32/encoder", debug_qos);
    pub_tension_ = this->create_publisher<std_msgs::msg::Float64>("/stm32/tension", debug_qos);
    pub_tension1_ = this->create_publisher<std_msgs::msg::Float64>("/stm32/tension1", debug_qos);
    pub_tension2_ = this->create_publisher<std_msgs::msg::Float64>("/stm32/tension2", debug_qos);

    if (!init_serial_port(port_name)) {
        RCLCPP_ERROR(this->get_logger(), "Serial initialization failed for %s: %s",
                     port_name.c_str(), strerror(errno));
        rclcpp::shutdown();
        return;
    }

    timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&STM32BridgeNode::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "???????????...");

    read_thread_ = std::thread(&STM32BridgeNode::serial_read_loop, this);
    publish_thread_ = std::thread(&STM32BridgeNode::publish_loop, this);
}

STM32BridgeNode::~STM32BridgeNode()
{
    running_ = false;
    queue_cv_.notify_all();
    if (read_thread_.joinable()) read_thread_.join();
    if (publish_thread_.joinable()) publish_thread_.join();
    if (serial_fd_ != -1) close(serial_fd_);
}

bool STM32BridgeNode::init_serial_port(const std::string& port_name)
{
    serial_fd_ = open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd_ == -1) return false;

    if (!configure_usb_cdc_port(serial_fd_)) {
        const int error = errno;
        close(serial_fd_);
        serial_fd_ = -1;
        errno = error;
        return false;
    }

    return true;
}

void STM32BridgeNode::serial_read_loop()
{
    // ==================== ?? 2??? ====================
    // ???????? CPU ?? 2?Jetson Orin ?????
    // ????????????
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(2, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    uint8_t buffer[8192];
    int buf_len = 0;
    const int packet_size = sizeof(UsbV4Packet);
    bool have_last_sequence = false;
    uint32_t last_sequence = 0;
    uint32_t last_timestamp_us = 0;

    while (running_ && rclcpp::ok()) {
        // Keep the read thread interruptible even when the MCU stops sending.
        pollfd port_event{serial_fd_, POLLIN, 0};
        const int ready = poll(&port_event, 1, 100);
        if (ready == 0 || (ready < 0 && errno == EINTR)) continue;
        if (ready < 0) {
            RCLCPP_ERROR(this->get_logger(), "Serial poll failed: %s", strerror(errno));
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        if (!(port_event.revents & (POLLIN | POLLERR | POLLHUP | POLLNVAL))) continue;
        const ssize_t n = (port_event.revents & POLLIN)
            ? read(serial_fd_, buffer + buf_len, sizeof(buffer) - buf_len) : 0;

        if (n > 0) {
            buf_len += n;
            int i = 0;
            int parsed_count = 0;  // ?????????

            // buffer 中可能一次 read 到多包，也可能从半包开始。
            // 所以这里用 while 扫描帧头/帧尾，逐包解析。
            while (i <= buf_len - packet_size) {
                if (buffer[i] == USB_PACKET_HEADER_0 && buffer[i + 1] == USB_PACKET_HEADER_1 &&
                    buffer[i + packet_size - 2] == USB_PACKET_TAIL_0 &&
                    buffer[i + packet_size - 1] == USB_PACKET_TAIL_1)
                {
                    UsbV4Packet usb_pkt;
                    memcpy(&usb_pkt, &buffer[i], packet_size);

                    if (!is_valid_usb_v4_packet(usb_pkt)) {
                        g_usb_bad_frames.fetch_add(1, std::memory_order_relaxed);
                        i++;
                        continue;
                    }

                    if (have_last_sequence) {
                        uint32_t gap = usb_pkt.sequence - last_sequence - 1U;
                        if (gap != 0U && gap < 0x80000000U) {
                            g_usb_lost_packets.fetch_add(gap, std::memory_order_relaxed);
                        }

                        uint32_t dt_us = usb_pkt.timestamp_us - last_timestamp_us;
                        g_usb_dt_sum_us.fetch_add(dt_us, std::memory_order_relaxed);
                        g_usb_dt_samples.fetch_add(1, std::memory_order_relaxed);
                        update_atomic_min(g_usb_dt_min_us, dt_us);
                        update_atomic_max(g_usb_dt_max_us, dt_us);
                    }
                    have_last_sequence = true;
                    last_sequence = usb_pkt.sequence;
                    last_timestamp_us = usb_pkt.timestamp_us;

                    g_mcu_imu1_parse_count.store(usb_pkt.imu1_parse_count, std::memory_order_relaxed);
                    g_mcu_imu2_parse_count.store(usb_pkt.imu2_parse_count, std::memory_order_relaxed);
                    g_mcu_encoder_parse_count.store(usb_pkt.encoder_parse_count, std::memory_order_relaxed);
                    g_mcu_force1_parse_count.store(usb_pkt.force1_parse_count, std::memory_order_relaxed);
                    g_mcu_force2_parse_count.store(usb_pkt.force2_parse_count, std::memory_order_relaxed);
                    g_mcu_usb_fifo_drop_count.store(usb_pkt.usb_fifo_drop_count, std::memory_order_relaxed);
                    g_mcu_usb_submit_ok_count.store(usb_pkt.usb_submit_ok_count, std::memory_order_relaxed);
                    g_mcu_usb_submit_busy_count.store(usb_pkt.usb_submit_busy_count, std::memory_order_relaxed);
                    g_mcu_usb_complete_count.store(usb_pkt.usb_complete_count, std::memory_order_relaxed);
                    g_mcu_usb_fifo_depth.store(usb_pkt.usb_fifo_depth, std::memory_order_relaxed);
                    g_mcu_usb_fifo_max_depth.store(usb_pkt.usb_fifo_max_depth, std::memory_order_relaxed);

                    SensorSample pkt = to_sensor_sample(usb_pkt);

                    {
                        std::lock_guard<std::mutex> lock(queue_mutex_);
                        // 发布线程如果暂时跟不上，丢最旧样本，保留最新样本。
                        // 对实时控制来说，最新数据比排队很久的旧数据更有价值。
                        if (packet_queue_.size() >= 100) {
                            packet_queue_.pop();
                            g_bridge_queue_drops.fetch_add(1, std::memory_order_relaxed);
                        }
                        packet_queue_.push(pkt);
                    }
                    parsed_count++;
                    g_host_packet_count.fetch_add(1, std::memory_order_relaxed);
                    i += packet_size;
                } else {
                    i++;
                }
            }

            if (i > 0) {
                buf_len -= i;
                memmove(buffer, buffer + i, buf_len);
            } else if (buf_len > static_cast<int>(sizeof(buffer) - packet_size)) {
                const int keep_len = packet_size - 1;
                memmove(buffer, buffer + buf_len - keep_len, keep_len);
                buf_len = keep_len;
                g_usb_bad_frames.fetch_add(1, std::memory_order_relaxed);
            }

            // ==================== ?? 3??? notify ====================
            // ?? read() ????????? notify ?????????
            if (parsed_count > 0) {
                queue_cv_.notify_one();
            }

        } else if (n == 0 || errno == EIO || errno == ENODEV) {
            // ==================== ?? 4?EOF ?? ====================
            // read() ?? 0 = ????
            RCLCPP_WARN(this->get_logger(), "STM32 serial disconnected; reconnecting");
            close(serial_fd_);
            serial_fd_ = -1;
            const std::string port_name = this->get_parameter("port").as_string();

            // ??????
            while (running_ && rclcpp::ok()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                if (init_serial_port(port_name)) {
                    buf_len = 0;
                    have_last_sequence = false;
                    RCLCPP_INFO(this->get_logger(), "STM32 serial reconnected");
                    break;
                }
            }
        } else {
            // n < 0
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                // ????????????????
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            } else {
                RCLCPP_ERROR(this->get_logger(), "read ??: %s", strerror(errno));
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
    }
}

void STM32BridgeNode::publish_loop()
{
    // ==================== ?? 5??? ====================
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(4, &cpuset);  // ????????????????
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);

    while (running_ && rclcpp::ok()) {
        std::queue<SensorSample> local_queue;
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_cv_.wait_for(lock, std::chrono::milliseconds(10),
                               [this] { return !packet_queue_.empty() || !running_; });

            if (!running_) break;
            if (!packet_queue_.empty()) {
                std::swap(local_queue, packet_queue_);
            }
        }

        while (!local_queue.empty()) {
            publish_data(&local_queue.front());
            local_queue.pop();
        }
    }
}

void STM32BridgeNode::publish_data(const SensorSample* pkt)
{
    const uint64_t publish_now_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    static uint64_t last_publish_us = 0;
    if (last_publish_us != 0) {
        const uint64_t gap_us = publish_now_us - last_publish_us;
        update_atomic_max(
            g_ros_publish_gap_max_us,
            static_cast<uint32_t>(std::min<uint64_t>(
                gap_us, std::numeric_limits<uint32_t>::max())));
    }
    last_publish_us = publish_now_us;
    g_ros_publish_count.fetch_add(1, std::memory_order_relaxed);

    ankle_interfaces::msg::AnkleSensorState state;
    state.header.stamp = this->now();
    state.sequence = pkt->sequence;
    state.timestamp_us = pkt->timestamp_us;
    state.imu1_roll = pkt->imu1_roll;
    state.imu1_pitch = pkt->imu1_pitch;
    state.imu1_yaw = pkt->imu1_yaw;
    state.imu1_acc_x = pkt->imu1_acc_x;
    state.imu1_acc_y = pkt->imu1_acc_y;
    state.imu1_acc_z = pkt->imu1_acc_z;
    state.imu1_gyro_x = pkt->imu1_gyro_x;
    state.imu1_gyro_y = pkt->imu1_gyro_y;
    state.imu1_gyro_z = pkt->imu1_gyro_z;
    state.imu2_roll = pkt->imu2_roll;
    state.imu2_pitch = pkt->imu2_pitch;
    state.imu2_yaw = pkt->imu2_yaw;
    state.imu2_acc_x = pkt->imu2_acc_x;
    state.imu2_acc_y = pkt->imu2_acc_y;
    state.imu2_acc_z = pkt->imu2_acc_z;
    state.imu2_gyro_x = pkt->imu2_gyro_x;
    state.imu2_gyro_y = pkt->imu2_gyro_y;
    state.imu2_gyro_z = pkt->imu2_gyro_z;
    state.encoder = pkt->encoder;
    state.tension = pkt->tension1;
    state.tension1 = pkt->tension1;
    state.tension2 = pkt->tension2;
    state.imu1_parse_count = pkt->imu1_parse_count;
    state.imu2_parse_count = pkt->imu2_parse_count;
    state.encoder_parse_count = pkt->encoder_parse_count;
    state.force_parse_count = pkt->force1_parse_count;
    state.force1_parse_count = pkt->force1_parse_count;
    state.force2_parse_count = pkt->force2_parse_count;
    state.usb_fifo_drop_count = pkt->usb_fifo_drop_count;
    state.usb_submit_ok_count = pkt->usb_submit_ok_count;
    state.usb_submit_busy_count = pkt->usb_submit_busy_count;
    state.usb_complete_count = pkt->usb_complete_count;
    state.usb_fifo_depth = pkt->usb_fifo_depth;
    state.usb_fifo_max_depth = pkt->usb_fifo_max_depth;
    // 新控制架构使用这一条统一 topic。
    pub_sensor_state_->publish(state);

    if ((pkt->sequence % debug_publish_divider_) != 0U) {
        return;
    }

    auto msg_imu1 = geometry_msgs::msg::Vector3();
    msg_imu1.x = pkt->imu1_roll; msg_imu1.y = pkt->imu1_pitch; msg_imu1.z = pkt->imu1_yaw;
    pub_imu1_->publish(msg_imu1);

    auto msg_imu2 = geometry_msgs::msg::Vector3();
    msg_imu2.x = pkt->imu2_roll; msg_imu2.y = pkt->imu2_pitch; msg_imu2.z = pkt->imu2_yaw;
    pub_imu2_->publish(msg_imu2);

    auto msg_enc = std_msgs::msg::Float64();
    msg_enc.data = pkt->encoder;
    pub_encoder_->publish(msg_enc);

    auto msg_ten = std_msgs::msg::Float64();
    msg_ten.data = pkt->tension1;
    pub_tension_->publish(msg_ten);

    auto msg_ten1 = std_msgs::msg::Float64();
    msg_ten1.data = pkt->tension1;
    pub_tension1_->publish(msg_ten1);

    auto msg_ten2 = std_msgs::msg::Float64();
    msg_ten2.data = pkt->tension2;
    pub_tension2_->publish(msg_ten2);
}

void STM32BridgeNode::timer_callback()
{
    const uint32_t dt_samples = g_usb_dt_samples.exchange(0, std::memory_order_relaxed);
    const uint64_t dt_sum_us = g_usb_dt_sum_us.exchange(0, std::memory_order_relaxed);
    const uint32_t dt_min_us = g_usb_dt_min_us.exchange(std::numeric_limits<uint32_t>::max(),
                                                        std::memory_order_relaxed);
    const uint32_t dt_max_us = g_usb_dt_max_us.exchange(0, std::memory_order_relaxed);
    const double dt_avg_us = dt_samples > 0 ? static_cast<double>(dt_sum_us) / dt_samples : 0.0;
    const uint32_t ros_publish_count =
        g_ros_publish_count.exchange(0, std::memory_order_relaxed);
    const uint32_t ros_publish_gap_max_us =
        g_ros_publish_gap_max_us.exchange(0, std::memory_order_relaxed);

    RCLCPP_INFO(
        this->get_logger(),
        "USB v4: rate=%u Hz, pub_rate=%u Hz, pub_gap_us(max)=%u, "
        "host_loss=%u, bridge_queue_drop=%u, bad_frame=%u, mcu_dt_us(avg/min/max)=%.1f/%u/%u, "
        "imu_parse=%u/%u, enc=%u, force=%u/%u, fifo(drop/depth/max)=%u/%u/%u, usb(ok/busy/complete)=%u/%u/%u",
        g_host_packet_count.exchange(0, std::memory_order_relaxed),
        ros_publish_count,
        ros_publish_gap_max_us,
        g_usb_lost_packets.exchange(0, std::memory_order_relaxed),
        g_bridge_queue_drops.exchange(0, std::memory_order_relaxed),
        g_usb_bad_frames.exchange(0, std::memory_order_relaxed),
        dt_avg_us,
        dt_min_us == std::numeric_limits<uint32_t>::max() ? 0 : dt_min_us,
        dt_max_us,
        g_mcu_imu1_parse_count.load(std::memory_order_relaxed),
        g_mcu_imu2_parse_count.load(std::memory_order_relaxed),
        g_mcu_encoder_parse_count.load(std::memory_order_relaxed),
        g_mcu_force1_parse_count.load(std::memory_order_relaxed),
        g_mcu_force2_parse_count.load(std::memory_order_relaxed),
        g_mcu_usb_fifo_drop_count.load(std::memory_order_relaxed),
        g_mcu_usb_fifo_depth.load(std::memory_order_relaxed),
        g_mcu_usb_fifo_max_depth.load(std::memory_order_relaxed),
        g_mcu_usb_submit_ok_count.load(std::memory_order_relaxed),
        g_mcu_usb_submit_busy_count.load(std::memory_order_relaxed),
        g_mcu_usb_complete_count.load(std::memory_order_relaxed));
}




