#include "ankle_perception/gait_estimator.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <numeric>
namespace ankle_perception {
static double mod1(double x) { return x-std::floor(x); }
double wrap(double x) { return mod1(x+.5)-.5; }
Model Model::load(const std::string& path) {
  std::ifstream in(path); std::string magic; Model m{}; int bins=0;
  if (!(in>>magic) || magic!="ANKLE_PHASE_V1") throw std::runtime_error("Invalid model: "+path);
  in>>m.sample_rate>>m.cutoff>>m.min_period>>m.max_period>>m.initial_period>>m.hs_offset;
  in>>m.gain>>m.max_correction>>m.search_window>>m.time_penalty>>m.confidence_scale
    >>m.min_confidence>>m.horizon>>m.period_window>>bins;
  if (!in || bins<3 || bins>100000 || m.period_window<1 || m.period_window>100)
    throw std::runtime_error("Invalid model dimensions");
  for (auto& x:m.mu) in>>x;
  for (auto& x:m.scale) in>>x;
  for (auto& x:m.weights) in>>x;
  m.bank.resize(bins);
  for (auto& row:m.bank) for (auto& x:row) in>>x;
  if (!in) throw std::runtime_error("Truncated model");
  const double parameters[]={m.sample_rate,m.cutoff,m.min_period,m.max_period,m.initial_period,m.hs_offset,
    m.gain,m.max_correction,m.search_window,m.time_penalty,m.confidence_scale,m.min_confidence,m.horizon};
  for (double x:parameters) if(!std::isfinite(x)) throw std::runtime_error("Nonfinite parameter");
  if (m.sample_rate!=100 || m.cutoff<=0 || m.min_period<=0 || m.max_period<=m.min_period ||
      m.initial_period<=0 || m.gain<0 || m.gain>1 || m.max_correction<0 || m.search_window<=0 ||
      m.search_window>=.5 || m.time_penalty<0 || m.confidence_scale<=0 ||
      m.min_confidence<0 || m.min_confidence>1 || m.horizon<0)
    throw std::runtime_error("Model parameter range error");
  double sum=0;
  for (int j=0;j<19;++j) {
    if (!std::isfinite(m.mu[j]) || !std::isfinite(m.scale[j]) || m.scale[j]<=0 ||
        !std::isfinite(m.weights[j]) || m.weights[j]<0) throw std::runtime_error("Invalid normalization");
    sum+=m.weights[j];
  }
  if (sum<=0) throw std::runtime_error("No active features");
  for(auto& x:m.weights) x/=sum;
  for(const auto& row:m.bank) for(double x:row)
    if(!std::isfinite(x)) throw std::runtime_error("Nonfinite template");
  return m;
}
bool HsDetector::update(double t, double gyro) {
  if(skip_<skip_samples_) { ++skip_; return false; }
  double previous=current_; current_=gyro;
  if(current_>=threshold_) {
    if(previous>=current_ && check_peak_) {
      peaks_[peak_index_]=previous; peak_index_=(peak_index_+1)%3;
      average_=std::accumulate(peaks_.begin(),peaks_.end(),0.)/3; check_peak_=false;
    }
    if(set_threshold_) threshold_=.5*average_;
    ms_=true; crossed_=false;
  }
  if(ms_ && previous>=0 && current_<=0) { crossed_=true; ms_=false; }
  if(crossed_ && previous<current_) {
    crossed_=false; ms_=false; skip_=0;
    const double millis=std::round(t*1000);
    if(first_hs_) { first_ms_=millis; first_hs_=false; }
    else if(second_hs_ && first_ms_-new_ms_>350) { new_ms_=millis; second_hs_=false; }
    else { new_ms_=millis; set_threshold_=true; }
    check_peak_=true; return true;
  }
  return false;
}
void Estimator::reset() { hs_=HsDetector{hs_initial_threshold_,static_cast<int>(std::lround(.06*m_.sample_rate))}; last_hs_=nan; periods_.clear(); period_=m_.initial_period; }
Estimate Estimator::update(double t,const Features& x,double gx) {
  Estimate o;
  if(!std::isfinite(t)||!std::isfinite(gx)) { reset(); return o; }
  for(double v:x) if(!std::isfinite(v)) { reset(); return o; }
  o.hs=hs_.update(t,gx);
  if(o.hs) {
    if(!std::isfinite(last_hs_)) { last_hs_=t; o.hs_anchor=true; }
    else {
      double duration=t-last_hs_;
      if(duration>=m_.min_period && duration<=m_.max_period) {
        const auto before=evaluate(t,x,false);
        if(before.ready) o.phase_before_hs=before.phase_fused;
        o.hs_anchor=true;
        periods_.push_back(duration);
        if(static_cast<int>(periods_.size())>m_.period_window) periods_.erase(periods_.begin());
        period_=std::accumulate(periods_.begin(),periods_.end(),0.)/periods_.size(); last_hs_=t; o.hs_accepted=true;
      } else if(duration>m_.max_period) { last_hs_=t; periods_.clear(); period_=m_.initial_period; o.hs_anchor=true; }
    }
  }
  auto output=evaluate(t,x,o.hs_anchor);
  output.hs=o.hs;output.hs_accepted=o.hs_accepted;output.hs_anchor=o.hs_anchor;
  output.phase_before_hs=o.phase_before_hs;
  return output;
}
Estimate Estimator::evaluate(double t,const Features& x,bool zero_at_anchor) const {
  Estimate o;
  if(!std::isfinite(last_hs_)) return o;
  o.period=period_;
  double age=t-last_hs_;
  o.phase_time=mod1(m_.hs_offset+age/period_);
  Features z{}; for(int j=0;j<19;++j) z[j]=(x[j]-m_.mu[j])/m_.scale[j];
  std::vector<int> candidates; std::vector<double> costs,distances;
  const int bins=static_cast<int>(m_.bank.size());
  for(int k=0;k<bins;++k) {
    double delta=wrap(double(k)/bins-o.phase_time);
    if(std::abs(delta)>m_.search_window) continue;
    double distance=0;
    for(int j=0;j<19;++j) distance+=(m_.bank[k][j]-z[j])*(m_.bank[k][j]-z[j])*m_.weights[j];
    candidates.push_back(k); distances.push_back(distance);
    costs.push_back(distance+m_.time_penalty*std::pow(delta/m_.search_window,2));
  }
  auto j=static_cast<std::size_t>(std::min_element(costs.begin(),costs.end())-costs.begin());
  double fine=0;
  if(j>0 && j+1<costs.size() && candidates[j+1]-candidates[j-1]==2) {
    double denom=costs[j-1]-2*costs[j]+costs[j+1];
    if(denom>std::numeric_limits<double>::epsilon())
      fine=std::clamp(.5*(costs[j-1]-costs[j+1])/denom,-.5,.5)/bins;
  }
  o.phase_state=mod1(double(candidates[j])/bins+fine);
  o.confidence=std::exp(-distances[j]/(2*m_.confidence_scale*m_.confidence_scale));
  o.ready=static_cast<int>(periods_.size())>=m_.period_window && age<=1.5*period_;
  o.correction=0;
  if(o.ready && o.confidence>=m_.min_confidence)
    o.correction=m_.gain*o.confidence*std::clamp(wrap(o.phase_state-o.phase_time),-m_.max_correction,m_.max_correction);
  // For HS-zero models, an accepted current HS defines exactly zero phase.
  if(zero_at_anchor && m_.hs_offset==0.0) o.correction=0;
  o.phase_fused=mod1(o.phase_time+o.correction);
  o.phase_future=mod1(o.phase_fused+m_.horizon/period_);
  o.next_hs=std::max(t,last_hs_+period_-o.correction*period_);
  return o;
}
Preprocessor::Preprocessor(const Model& m):alpha_(1-std::exp(-2*std::acos(-1.)*m.cutoff/m.sample_rate)) {}
void Preprocessor::reset() { first_=true; }
Features Preprocessor::update(Features x) {
  constexpr int angles[]={1,2,3,10,11,12};
  if(first_) { previous_=x; unwrapped_=x; filtered_=x; first_=false; return x; }
  for(int j:angles) {
    double d=x[j]-previous_[j]; double short_d=d-360*std::floor((d+180)/360);
    if(short_d==-180 && d>0) short_d=180;
    unwrapped_[j]+=short_d; previous_[j]=x[j]; x[j]=unwrapped_[j];
  }
  for(int j=0;j<19;++j) filtered_[j]+=alpha_*(x[j]-filtered_[j]);
  return filtered_;
}
}
