#include "../src/sol_tracking_table.hpp"
#include <cassert>

int main(int argc, char** argv) {
  sol::Plan p{2,2,253,2,-1,false,true,20,140,-1,12,-1,.2,.1,6,1,.02,.001,.001,0};
  p.validate();
  assert(p.reference(0,2)==2 && p.reference(.5,2)==6 && p.reference(1,2)==2);
  sol::PID pid;
  assert(pid.step(p,5,90,1,.001)<0);
  for (double force : {-1.01,12.,double(NAN)}) {
    bool rejected=false;
    try { p.check(90,force); } catch (const std::runtime_error&) { rejected=true; }
    assert(rejected);
  }
  auto pos=p;
  pos.position=true;
  pos.target=100;
  pos.validate();
  sol::PID pos_pid;
  assert(pos_pid.step(pos,100,90,1,.001)>0);
  assert(pos_pid.step(pos,140,139.99,1,.001)<=.01*sol::radians/p.age+1.e-12);
  auto invalid=p;
  invalid.kp=NAN;
  bool rejected=false;
  try { invalid.validate(); } catch (const std::runtime_error&) { rejected=true; }
  assert(rejected);
  std::vector<sol::Sample> samples;
  for (int i=0; i<=200; ++i) {
    double t=i*.005, ref=p.reference(t,2);
    samples.push_back({t,.005,ref,90.,-2.,2.,pid.step(p,ref,90,2,.005)});
  }
  std::vector<sol::ForcePacket> packets;
  for (uint32_t i=0; i<=1000; ++i) {
    double raw = i==503 ? -9. : -2.;
    packets.push_back({100+i*.001,raw,0xfffffff0u+i,0xffffff00u+i*1000u,i,true});
  }
  if (argc==2) {
    auto dir=std::filesystem::u8path(argv[1]);
    std::filesystem::create_directories(dir);
    sol::export_csv(dir,p,samples,samples.size());
    assert(sol::export_force_csv(dir,p,packets,100,101,samples,samples.size()));
    std::ifstream force(dir/std::filesystem::u8path("拉力采样.csv"));
    std::string line;
    std::getline(force,line);
    int data_rows=0;
    while (std::getline(force,line)) {
      if (data_rows==503) {
        assert(line.find("0.503,")==0);
        assert(line.find(",tension2,-9,9,")!=std::string::npos);
      }
      ++data_rows;
    }
    assert(data_rows==1001);

  }
}
