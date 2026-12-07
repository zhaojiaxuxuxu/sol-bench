#include "ankle_perception/gait_estimator.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <algorithm>
using namespace ankle_perception;
int main(int argc,char** argv) {
 if(argc!=3 && argc!=4) {std::cerr<<"verify_golden model golden.csv\n";return 2;}
 try {
  auto model=Model::load(argv[1]);Estimator core(model);
  if(argc==4) {
    std::ifstream raw(argv[3]);if(!raw) throw std::runtime_error("Missing preprocessing fixture");
    std::string line;int segment=-1,rows=0;double maximum=0;Preprocessor pre(model);
    while(std::getline(raw,line)) {
      std::stringstream ss(line);std::string cell;std::vector<double> v;
      while(std::getline(ss,cell,','))v.push_back(std::stod(cell));
      if(v.size()!=39)throw std::runtime_error("Preprocess fixture column count");
      if(segment!=int(v[0])) {pre.reset();segment=int(v[0]);}
      Features x{};std::copy_n(v.begin()+1,19,x.begin());auto y=pre.update(x);
      for(int j=0;j<19;++j) {
        double error=std::abs(y[j]-v[20+j]);maximum=std::max(maximum,error);
        if(!std::isfinite(error)||error>1e-8)throw std::runtime_error("Preprocessing mismatch");
      }
      ++rows;
    }
    if(rows==0)throw std::runtime_error("Empty preprocessing fixture");
    std::cout<<"PASS preprocessing rows="<<rows<<" maximum_absolute_error="<<maximum<<"\n";
  }
  std::ifstream f(argv[2]);if(!f) throw std::runtime_error("Missing fixture");
  std::string line;int segment=-1,n=0,ready=0;double max_error=0;
  while(std::getline(f,line)) {
   std::stringstream ss(line);std::string cell;std::vector<double> v;
   while(std::getline(ss,cell,',')) v.push_back(std::stod(cell));
   if(v.size()!=31) throw std::runtime_error("Fixture column count");
   if(int(v[0])!=segment) {core.reset();segment=int(v[0]);}
   Features x{};std::copy_n(v.begin()+2,19,x.begin());
   auto o=core.update(v[1],x,v[21]);++n;
   if(o.ready!=bool(v[22])) throw std::runtime_error("Ready mismatch row "+std::to_string(n));
   ready+=o.ready;
   if(o.hs!=bool(v[23])) throw std::runtime_error("HS candidate mismatch");
   double actual[]={o.phase_time,o.phase_state,o.phase_fused,o.period,o.confidence,o.correction,o.next_hs};
   for(int j=0;j<7;++j) {
    double expected=v[24+j];
    if(std::isnan(expected)&&std::isnan(actual[j])) continue;
    double error=std::abs(actual[j]-expected);
    if(!std::isfinite(error)||error>1e-8) throw std::runtime_error("Numerical mismatch row "+std::to_string(n)+" field "+std::to_string(j));
    max_error=std::max(max_error,error);
   }
  }
  if(n==0||ready==0) throw std::runtime_error("No usable fixture rows");
  // Invalid input must invalidate and clear HS history.
  Features bad{};bad[0]=std::numeric_limits<double>::infinity();
  if(core.update(1,bad,0).ready) throw std::runtime_error("Invalid input accepted");
  core.reset();Features zero{};if(core.update(0,zero,0).ready) throw std::runtime_error("Reset failed");
  Preprocessor pre(model);Features x{};x[1]=179;pre.update(x);x[1]=-179;
  double alpha=1-std::exp(-2*std::acos(-1.)*model.cutoff/model.sample_rate);
  if(std::abs(pre.update(x)[1]-(179+2*alpha))>1e-10) throw std::runtime_error("Unwrap/LPF failed");
  std::cout<<"PASS rows="<<n<<" ready="<<ready<<" maximum_absolute_error="<<max_error<<"; invalid/reset/unwrap checks passed\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
