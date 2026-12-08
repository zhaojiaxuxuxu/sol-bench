#include "sol_tracking_table.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ankle_interfaces/msg/ankle_sensor_state.hpp>
#include <ankle_interfaces/msg/motor_command.hpp>
#include <ankle_interfaces/msg/motor_state.hpp>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <atomic>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Force = ankle_interfaces::msg::AnkleSensorState;
using State = ankle_interfaces::msg::MotorState;
using Command = ankle_interfaces::msg::MotorCommand;
namespace fs = std::filesystem;

static double seconds() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

struct Feedback {
  double raw = NAN, force_at = -INFINITY, state_at = -INFINITY;
  uint32_t count = 0;
  bool seen = false, enabled = false;
};

class MotorFeedback {
  int fd_;
public:
  double angle = NAN, angle_at = -INFINITY, status_at = -INFINITY;
  unsigned pattern = 0, fault = 0;
  MotorFeedback(const std::string& iface, const sol::Plan& p) {
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = if_nametoindex(iface.c_str());
    unsigned ids = (unsigned(p.motor)<<8) | unsigned(p.master);
    can_filter filters[]{{CAN_EFF_FLAG | 0x11000000u | ids, 0xdfffffffu},
                         {CAN_EFF_FLAG | 0x02000000u | ids, 0xdf00ffffu}};
    fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (fd_ < 0 || !address.can_ifindex ||
        setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters)) < 0 ||
        bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
      if (fd_ >= 0) close(fd_);
      throw std::runtime_error("无法打开 CAN 反馈接口");
    }
  }
  ~MotorFeedback() { close(fd_); }
  void poll(double now) {
    for (int i=0; i<64; ++i) {
      can_frame f{};
      auto n = recv(fd_, &f, sizeof(f), MSG_DONTWAIT);
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
      if (n != sizeof(f)) throw std::runtime_error("CAN 读取失败");
      if (f.can_dlc != 8) continue;
      if (((f.can_id >> 24) & 31) == 2) {
        status_at = now;
        fault = (f.can_id >> 16) & 63;
        pattern = (f.can_id >> 22) & 3;
      } else if (f.data[0] == 0x19 && f.data[1] == 0x70) {
        float rad;
        std::memcpy(&rad, f.data+4, sizeof(rad));
        if (!std::isfinite(rad) || (now-angle_at <= .1 && std::abs(rad/sol::radians-angle)>180))
          throw std::runtime_error("机械角度无效或跳变");
        angle = rad/sol::radians;
        angle_at = now;
      }
    }
    throw std::runtime_error("CAN 反馈积压");
  }
};

static int execute(int permit_fd, const fs::path& dir, const std::string& iface) {
  sol::Plan p{};
  std::ifstream input(dir/"trial.cfg");
  if (!(input >> p.channel >> p.motor >> p.master >> p.sensor >> p.direction >> p.position >> p.peak
        >> p.low >> p.high >> p.min_force >> p.max_force >> p.factor >> p.speed_limit >> p.age
        >> p.target >> p.duration >> p.kp >> p.ki >> p.kd >> p.ff))
    throw std::runtime_error("试验参数不完整");
  p.validate();
  constexpr auto period = 5ms;
  std::vector<sol::Sample> rows(static_cast<size_t>(std::ceil(p.duration*200))+8);
  std::vector<sol::ForcePacket> packets;
  packets.reserve(static_cast<size_t>(std::ceil(p.duration*1100))+2048);
  std::atomic<double> record_start{INFINITY}, record_stop{INFINITY};
  std::atomic<bool> record_full{false};
  size_t count = 0;
  auto node = std::make_shared<rclcpp::Node>("sol_native_tracking");
  auto base = "/ankle/motor_"+std::to_string(p.channel);
  auto pub = node->create_publisher<Command>(base+"/cmd",rclcpp::QoS(1).reliable());
  Feedback feedback;
  std::mutex mutex;
  auto stamp = [&](const builtin_interfaces::msg::Time& header) {
    double lag = (node->now()-rclcpp::Time(header)).seconds();
    return lag >= 0 && lag <= p.age ? seconds()-lag : -INFINITY;
  };
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  auto sensor = node->create_subscription<Force>("/ankle/sensor_state",
      rclcpp::SensorDataQoS().keep_last(128),[&](Force::ConstSharedPtr msg){
    double received = stamp(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex);
    auto counter = p.sensor==1 ? msg->force1_parse_count : msg->force2_parse_count;
    const bool updated = feedback.seen && counter != feedback.count;
    if (updated) feedback.force_at = received;
    feedback.raw = p.sensor==1 ? msg->tension1 : msg->tension2;
    feedback.count = counter;
    feedback.seen = true;
    if (std::isfinite(received) && received>=record_start.load() && received<=record_stop.load()) {
      if (packets.size()==packets.capacity()) record_full=true;
      else packets.push_back({received,feedback.raw,msg->sequence,msg->timestamp_us,counter,updated});
    }
  });
  auto state = node->create_subscription<State>(base+"/state",qos,[&](State::ConstSharedPtr msg){
    double received = stamp(msg->header.stamp);
    std::lock_guard<std::mutex> lock(mutex);
    feedback.enabled = msg->enabled;
    feedback.state_at = received;
  });
  auto snapshot = [&] { std::lock_guard<std::mutex> lock(mutex); return feedback; };
  auto send = [&](double speed, bool enable) {
    Command cmd;
    cmd.header.stamp = node->now();
    cmd.mode = Command::MODE_VELOCITY;
    cmd.enable = enable;
    cmd.velocity = speed;
    pub->publish(cmd);
  };
  MotorFeedback can(iface,p);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::atomic<bool> finish_callbacks{false};
  std::thread callbacks([&]{
    try {
      while (!finish_callbacks && rclcpp::ok()) executor.spin_once(5ms);
    } catch (const std::exception&) { finish_callbacks=true; }
  });
  double previous = seconds(), opened=previous, armed=0, started=0, permit=-INFINITY, origin=0;
  bool attempted = false;
  auto deadline = Clock::now();
  sol::PID pid;
  std::string result = "已完成";
  try {
    while (rclcpp::ok()) {
      if (finish_callbacks) throw std::runtime_error("ROS 反馈线程已退出");
      if (record_full) throw std::runtime_error("拉力记录缓冲区已满");
      const double now = seconds(), dt = now-previous;
      previous = now;
      double token;
      ssize_t bytes;
      while ((bytes=recv(permit_fd,&token,sizeof(token),MSG_DONTWAIT)) == sizeof(token))
        if (std::isfinite(token) && token <= seconds()) permit=token;
      if (bytes >= 0 || (errno!=EAGAIN && errno!=EWOULDBLOCK)) throw std::runtime_error("上位机已请求停止");
      can.poll(now);
      const Feedback f=snapshot();
      bool fresh = now-f.force_at<=p.age && now-f.state_at<=p.age &&
                   now-can.angle_at<=p.age && now-can.status_at<=p.age;
      const double force=f.raw*p.factor;
      if (attempted && dt>.05)
        throw std::runtime_error("控制周期超时："+std::to_string(dt*1000)+" ms，阈值 50 ms");
      if (attempted && (now-permit>.06 || !fresh || can.fault))
        throw std::runtime_error("监督心跳、传感器反馈超时或电机故障");
      if (!attempted && now-opened>4)
        throw std::runtime_error("启动超时，请检查传感器、驱动和电机停止状态");
      if (attempted || (fresh && now-permit<=.06 && !f.enabled && !can.fault &&
                        can.pattern==0 && pub->get_subscription_count()==1)) {
        p.check(can.angle,force);
        if (!attempted) {
          origin = p.position ? can.angle : force;
          if (!p.position && p.peak && p.target<=origin) throw std::runtime_error("单峰必须高于起始拉力");
          armed=now;
          attempted=true;
        }
        if (!started && f.enabled && can.pattern==2 && std::min(f.state_at,can.status_at)>armed) {
          started=now;
          record_start=started;
        }
        if (!started && now-armed>.6) throw std::runtime_error("未确认使能："+std::to_string((now-armed)*1000)+" ms");
        if (started && (!f.enabled || can.pattern!=2)) throw std::runtime_error("驱动运行状态丢失");
        const double elapsed = started ? now-started : 0.;
        const bool done = started && elapsed>=p.duration;
        const double ref = p.reference(elapsed,origin);
        double speed = started && !done ? pid.step(p,ref,can.angle,force,dt) : 0.;
        const double cost=seconds()-now;
        if (cost>.04) throw std::runtime_error("指令发送前超时："+std::to_string(cost*1000)+" ms");
        send(speed,!done);
        if (started) {
          if (count==rows.size()) throw std::runtime_error("记录缓冲区已满");
          rows[count++]={elapsed,dt,ref,can.angle,f.raw,force,speed};
        }
        if (done) break;
      }
      deadline += period;
      const auto after=Clock::now();
      if (deadline<after) deadline += ((after-deadline)/period+1)*period;
      std::this_thread::sleep_until(deadline);
    }
    if (!rclcpp::ok()) result="ROS 已关闭";
  } catch (const std::exception& e) { result=e.what(); }
  record_stop=seconds();
  if (attempted) {
    const double stop_at=seconds();
    bool disabled=false;
    try {
      do {
        send(0,false);
        std::this_thread::sleep_for(5ms);
        can.poll(seconds());
        auto f=snapshot();
        disabled=!f.enabled && can.pattern==0 && std::min(f.state_at,can.status_at)>stop_at;
      } while (!disabled && seconds()-stop_at<.6 && rclcpp::ok());
    } catch (const std::exception&) {}
    if (!disabled) result+=" · 未确认驱动失能";
  }
  finish_callbacks=true;
  callbacks.join();
  sol::export_csv(dir,p,rows,count);
  if (!sol::export_force_csv(dir,p,packets,record_start.load(),record_stop.load(),rows,count))
    result+=" · STM32 时间或序号回退，拉力表截至回退前";
  std::ofstream report;
  report.exceptions(std::ios::badbit | std::ios::failbit);
  report.open(dir/"result.txt");
  report << result << '\n' << std::setprecision(12) << origin << '\n';
  report.close();
  return 0;
}

int main(int argc,char** argv) {
  if (argc!=4) return 2;
  try {
    rclcpp::init(argc,argv);
    int rc=execute(std::stoi(argv[1]),argv[2],argv[3]);
    rclcpp::shutdown();
    return rc;
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
