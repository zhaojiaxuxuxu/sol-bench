#include "ankle_perception/gait_estimator.hpp"
#include "ankle_perception/oscillator_comparison.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ankle_interfaces/msg/ankle_sensor_state.hpp>
#include <ankle_interfaces/msg/gait_state.hpp>
#include <ankle_interfaces/msg/gait_comparison.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <algorithm>
#include <stdexcept>
using namespace ankle_perception;
using Sensor=ankle_interfaces::msg::AnkleSensorState;
using Comparison=ankle_interfaces::msg::GaitComparison;
using MethodResult=ankle_interfaces::msg::PhaseResult;
class PerceptionNode:public rclcpp::Node {
 public:
  PerceptionNode():Node("ankle_perception") {
    auto path=declare_parameter<std::string>("model_path","");
    model_id_=declare_parameter<std::string>("model_id","flat_E23");
    timeout_=declare_parameter<double>("sensor_timeout_ms",60.);
    count_timeout_=declare_parameter<double>("parse_timeout_ms",60.);
    const auto hs_threshold=declare_parameter<double>("hs_initial_threshold_deg_s",100.);
    if(!std::isfinite(hs_threshold) || hs_threshold<=0) throw std::runtime_error("HS initial threshold must be positive");
    if(!std::isfinite(timeout_) || !std::isfinite(count_timeout_) || timeout_<=0 || count_timeout_<=0)
      throw std::runtime_error("Timeout must be finite and positive");
    auto model=Model::load(path);
    rate_=declare_parameter<double>("update_rate_hz",200.);
    if(rate_!=100. && rate_!=200.) throw std::runtime_error("update_rate_hz must be 100 or 200");
    // Model files retain their training rate; the filter and HS timing use the runtime rate.
    model.sample_rate=rate_;
    dt_=1./rate_;
    oscillator_=std::make_unique<OscillatorComparison>(
      rate_,model.min_period,model.max_period,model.initial_period);
    estimator_=std::make_unique<Estimator>(std::move(model),hs_threshold);
    pre_=std::make_unique<Preprocessor>(estimator_->model());
    auto qos=rclcpp::SensorDataQoS(); qos.keep_last(100);
    pub_=create_publisher<ankle_interfaces::msg::GaitState>("/ankle/gait_state",10);
    comparison_pub_=create_publisher<Comparison>("/ankle/gait_comparison",32);
    sub_=create_subscription<Sensor>("/ankle/sensor_state",qos,
      [this](Sensor::ConstSharedPtr msg){receive(*msg);});
    last_arrival_=std::chrono::steady_clock::now();
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this] {
      if(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-last_arrival_).count()>timeout_) {
        reset(); publish(Estimate{},last_msg_,last_sample_time_,"sensor_timeout");
      }
    });
    RCLCPP_INFO(get_logger(),"Perception: %s, %.0f Hz grid, four methods",model_id_.c_str(),rate_);
  }
 private:
  void reset() { active_=false; estimator_->reset(); pre_->reset(); oscillator_->reset(); }
  Features physical(const Sensor& m) {
    Features x{m.encoder,m.imu1_roll,m.imu1_pitch,m.imu1_yaw,m.imu1_acc_x,m.imu1_acc_y,m.imu1_acc_z,
      m.imu1_gyro_x,m.imu1_gyro_y,m.imu1_gyro_z,m.imu2_roll,m.imu2_pitch,m.imu2_yaw,
      m.imu2_acc_x,m.imu2_acc_y,m.imu2_acc_z,m.imu2_gyro_x,m.imu2_gyro_y,m.imu2_gyro_z};
    for(int j:{7,8,9,16,17,18}) x[j]*=180/std::acos(-1.);
    x[7]=-x[7]; return x;
  }
  void receive(const Sensor& m) {
    last_arrival_=std::chrono::steady_clock::now(); last_msg_=m;
    Features x=physical(m);
    for(double v:x) if(!std::isfinite(v)) {reset();publish({},m,last_sample_time_,"nonfinite_input");return;}
    uint32_t dt=active_ ? m.timestamp_us-previous_.timestamp_us : 0;
    uint32_t ds=active_ ? m.sequence-previous_.sequence : 1;
    // Unsigned subtraction accepts normal uint32 wrap; reset/reorder yields a huge delta.
    if(active_ && (dt==0 || dt>20000 || ds!=1)) {
      reset(); publish({},m,last_sample_time_,"sequence_or_time_gap");
    }
    if(!active_) {
      active_=true; elapsed_=0; next_grid_=dt_;
      previous_=m; previous_x_=x; counts_={m.imu1_parse_count,m.imu2_parse_count,m.encoder_parse_count};
      changed_at_.fill(0); publish({},m,0,"warming_up");return;
    }
    double current_time=elapsed_+double(dt)*1e-6;
    std::array<uint32_t,3> counts{m.imu1_parse_count,m.imu2_parse_count,m.encoder_parse_count};
    for(int j=0;j<3;++j) {
      if(counts[j]!=counts_[j]) {counts_[j]=counts[j];changed_at_[j]=current_time;}
      if((current_time-changed_at_[j])*1000>count_timeout_) {
        reset();publish({},m,current_time,"sensor_parse_stalled");return;
      }
    }
    // Previous-sample hold, never interpolate using a future packet.
    while(next_grid_<=current_time+1e-10) {
      bool exact=std::abs(next_grid_-current_time)<1e-10;
      const auto& sample=exact?m:previous_;
      const auto& selected=exact?x:previous_x_;
      auto filtered=pre_->update(selected);
      auto o=estimator_->update(next_grid_,filtered,selected[7]);
      last_sample_time_=next_grid_;
      const auto comparison=oscillator_->update(next_grid_,selected[0],selected[7],o.hs_anchor);
      publish(o,sample,next_grid_,o.ready?"tracking":"warming_up",&comparison);
      next_grid_+=dt_;
    }
    elapsed_=current_time;previous_=m;previous_x_=x;
  }
  static MethodResult method_message(const AoResult& value) {
    MethodResult message;
    message.phase=value.phase;message.period_s=value.period;
    message.phase_before_hs=value.before_anchor;message.fit_ms=value.fit_ms;
    message.valid=value.valid;message.status=value.status;
    return message;
  }
  void publish(const Estimate& o,const Sensor& source,double t,const std::string& status,
               const std::array<AoResult,3>* comparison=nullptr) {
    ankle_interfaces::msg::GaitState s;
    s.header.stamp=now();s.source_sequence=source.sequence;s.source_timestamp_us=source.timestamp_us;
    s.sample_time_s=t;s.model_id=model_id_;s.phase_time=o.phase_time;s.phase_state=o.phase_state;
    s.phase_fused=o.phase_fused;s.phase_future=o.phase_future;s.period_s=o.period;
    s.confidence=o.confidence;s.correction=o.correction;
    s.time_to_next_hs_s=std::isfinite(o.next_hs)?std::max(0.,o.next_hs-t):ankle_perception::nan;
    s.hs_candidate=o.hs;s.hs_accepted=o.hs_accepted;s.ready=o.ready;s.valid=o.ready&&std::isfinite(o.phase_fused);
    s.status=status;pub_->publish(s);

    Comparison c;
    c.header=s.header;c.comparison_sequence=++comparison_sequence_;
    c.source_sequence=s.source_sequence;
    c.source_timestamp_us=s.source_timestamp_us;c.sample_time_s=t;
    c.update_rate_hz=rate_;c.model_id=model_id_;
    c.input_status=comparison?"ok":status;
    c.hs_candidate=o.hs;c.hs_accepted=o.hs_accepted;c.hs_anchor=o.hs_anchor;
    c.encoder=comparison?source.encoder:ankle_perception::nan;
    c.imu1_gyro_x_rad_s=comparison?source.imu1_gyro_x:ankle_perception::nan;
    c.imu1_neg_gyro_x_deg_s=-c.imu1_gyro_x_rad_s*180/std::acos(-1.);
    AoResult baseline;
    baseline.phase=o.phase_fused;baseline.period=o.period;
    baseline.before_anchor=o.phase_before_hs;baseline.fit_ms=ankle_perception::nan;
    baseline.valid=s.valid;baseline.status=status.c_str();
    c.baseline=method_message(baseline);
    AoResult unavailable;
    unavailable.status=status.c_str();
    c.single_imu=method_message(comparison?(*comparison)[0]:unavailable);
    c.dual_encoder=method_message(comparison?(*comparison)[1]:unavailable);
    c.dual_imu=method_message(comparison?(*comparison)[2]:unavailable);
    comparison_pub_->publish(c);
  }
  uint64_t comparison_sequence_=0;
  std::string model_id_;double timeout_,count_timeout_,rate_,dt_;
  std::unique_ptr<OscillatorComparison> oscillator_;
  std::unique_ptr<Estimator> estimator_;std::unique_ptr<Preprocessor> pre_;
  bool active_=false;double elapsed_=0,next_grid_=0,last_sample_time_=0;
  Sensor previous_,last_msg_;Features previous_x_{};
  std::array<uint32_t,3> counts_{};std::array<double,3> changed_at_{};
  std::chrono::steady_clock::time_point last_arrival_;
  rclcpp::Publisher<ankle_interfaces::msg::GaitState>::SharedPtr pub_;
  rclcpp::Publisher<Comparison>::SharedPtr comparison_pub_;
  rclcpp::Subscription<Sensor>::SharedPtr sub_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv) {
 rclcpp::init(argc,argv);
 try {rclcpp::spin(std::make_shared<PerceptionNode>());}
 catch(const std::exception& e) {RCLCPP_FATAL(rclcpp::get_logger("ankle_perception"),"%s",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
