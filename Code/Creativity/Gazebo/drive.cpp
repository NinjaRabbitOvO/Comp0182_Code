#include <gz/sim/TestFixture.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/common/Console.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <fstream>
std::ofstream frames;
void streamFrame(const gz::msgs::Image &m){
 const auto &t=m.header().stamp();
 double seconds=t.sec()+t.nsec()*1e-9;
 frames.write((char*)&seconds,8);
 frames.write(m.data().data(),m.data().size());
}
#include <iostream>
#include <cmath>
#include <algorithm>
using namespace gz::sim;
namespace cp=gz::sim::components;
struct Bot {Entity body=0,l=0,r=0; std::vector<double> x,y;};
int main(int argc,char **argv){
 std::string id=argv[1];std::ifstream f(id+".txt"); int n,T;f>>n>>T;
 std::vector<Bot> bots(n);for(auto &b:bots){b.x.resize(T+1);b.y.resize(T+1);for(int j=0;j<=T;j++)f>>b.x[j]>>b.y[j];}
 std::ofstream log(id+".csv");log<<"time,step,robot,x,y,z,yaw,left_rad_s,right_rad_s\n";
 gz::common::Console::SetVerbosity(4);std::cerr<<"loading\n";frames.open("cam"+id+".bin",std::ios::binary);
 gz::transport::Node node;node.Subscribe("/overhead",streamFrame);
 TestFixture sim("cam"+id+".sdf");std::cerr<<"loaded\n";int step=1,iter=0,stable=0;bool done=false;
 sim.OnPreUpdate([&](const UpdateInfo &info,EntityComponentManager &ecm){
 bool all=true;iter++;
 for(int i=0;i<n;i++){
 auto &b=bots[i];std::string name(1,'A'+i);
 if(!b.body){b.body=ecm.EntityByComponents(cp::Model(),cp::Name(name)); Model m(b.body);b.l=m.JointByName(ecm,"left");b.r=m.JointByName(ecm,"right");if(!b.l||!b.r){std::cerr<<"missing robot "<<name;exit(2);}}
 auto pose=ecm.Component<cp::Pose>(b.body)->Data();
 double x=pose.Pos().X(),y=pose.Pos().Y(),yaw=pose.Rot().Yaw(),dx=b.x[step]-x,dy=b.y[step]-y,d=hypot(dx,dy);
 double e=remainder(atan2(dy,dx)-yaw,6.28318530718),v=0,w=0;
 if(!done&&d>0.009&&iter>40){all=false;w=std::clamp(5*e,-1.35,1.35);if(fabs(e)<.10)v=std::min(.20,2.8*d);}
 double l=(v-.09*w)/.04,r=(v+.09*w)/.04;
 ecm.SetComponentData<cp::JointVelocityCmd>(b.l,std::vector<double>{l});ecm.SetComponentData<cp::JointVelocityCmd>(b.r,std::vector<double>{r});
 if(iter%4==0)log<<std::chrono::duration<double>(info.simTime).count()<<","<<step<<","<<name<<","<<x<<","<<y<<","<<pose.Pos().Z()<<","<<yaw<<","<<l<<","<<r<<"\n";
 }
 if(!done&&iter>40&&(stable=all?stable+1:0)>=30){std::cout<<step<<" "<<iter<<std::endl;stable=0;if(step==T)done=true;else step++;}
 }).Finalize();
 for(int i=0;i<(argc>2?3:240)&&!done;i++)if(!sim.Server()->Run(true,100,false))return 3;
 sim.Server()->Run(true,120,false);log.close();return done?0:4;
}
