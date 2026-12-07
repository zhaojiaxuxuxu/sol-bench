#include "ankle_perception/gait_estimator.hpp"
#include <cmath>
#include <iostream>
#include <string>
int main(int argc,char**argv){
 if(argc!=2)return 2;const char* names[]={"flat","uphill","downhill","stairs_up","stairs_down"};
 for(auto n:names){auto m=ankle_perception::Model::load(std::string(argv[1])+"/"+n+".model");if(m.hs_offset!=0||m.bank.size()!=1000)return 3;ankle_perception::Estimator e(m);int ready=0,hs=0;
 for(int i=0;i<3000;i++){double t=i*.01;auto o=e.update(t,m.mu,160*std::sin(2*std::acos(-1.)*t/1.5));if(o.ready)ready++;if(o.ready&&o.hs){hs++;if(std::abs(o.phase_fused)>1e-10){std::cerr<<n<<" HS not zero\n";return 4;}}}
 if(!ready||!hs){std::cerr<<n<<" no tracking\n";return 5;}std::cout<<n<<" ready="<<ready<<" zero_HS="<<hs<<"\n";}
}
