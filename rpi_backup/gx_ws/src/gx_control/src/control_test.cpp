/** @file control_test.cpp
 * @brief 合成定位、雷达障碍物、视觉与机械臂回执，走完双轮任务。
 */
#include "executor.hpp"
#include "radar_pose.hpp"
#include <iostream>
#include <stdexcept>
using namespace gx;
#define REQUIRE(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)

int main() {
    REQUIRE(radar_pose_matches(0., 0.));
    REQUIRE(radar_pose_matches(72., 72.));
    REQUIRE(!radar_pose_matches(-1., -1.));
    REQUIRE(!radar_pose_matches(72., 0.));
    REQUIRE(!radar_pose_matches(73., 73.));
    REQUIRE(!radar_pose_matches(NAN, NAN));
    REQUIRE(plan({255,500}, {800,500}, {}, 260.).empty());
    REQUIRE(!plan({260,500}, {800,500}, {}, 260.).empty());
    Executor e;
    e.job=Mission(320,240);
    e.stations={{"raw",{600,600,0}},{"process",{1750,600,9000}},
                {"storage",{1750,1700,18000}},{"finish",{600,1700,27000}}};
    REQUIRE(e.job.start("156+123+516+231",0));
    P car{400,450,0};
    int arm=0, result=0, moves=0, actions=0;
    const std::vector<P> obs={{1100,600},{1750,1100}};
    for(int i=1; i<=500 && e.job.current(); ++i) {
        double t=i*.1;
        auto s=*e.job.current();
        P target=e.stations.at(s.station);
        auto path=plan(car,target,obs,180);
        REQUIRE(path.size()>=2);
        if(s.slot && !e.issued) {
            B b={170,uint8_t(s.ring?6:10),uint8_t(s.ring?22:17),
                 uint8_t(s.ring?s.ring:s.color),1,64,0,240};
            if(!s.ring) b.resize(12);
            uint8_t sum=0;
            for(size_t j=2;j<b.size();++j) sum+=b[j];
            b.push_back(sum);
            e.job.observe(b,i*100);
        }
        B fb={'F','P',5};
        put(fb,i); put(fb,arm); put(fb,result); put(fb,0);
        fb.push_back(3); put(fb,crc(fb,12));
        for(auto byte:fb) e.receive(byte,t);
        if(i==1) {
            Executor bad=e;
            REQUIRE(!bad.update(t,false,car,path)[11] && bad.locked);
            bad=e;
            REQUIRE(!bad.update(t+.3,true,car,path)[11] && bad.locked);
            bad=e;
            REQUIRE(!bad.update(t,true,car,{})[11] && bad.locked);
            bad=e;
            bad.flags=1;
            REQUIRE(!bad.update(t,true,car,path)[11] && bad.locked);
        }
        auto b=e.update(t,true,car,path);
        REQUIRE(!e.locked && b.size()==14 && u(b,12)==crc(b,12));
        if(b[11] && b[2]==3) {
            car={double(u(b,5)),double(u(b,7)),int(u(b,9))};
            ++moves;
        }
        if(b[11] && b[2]==4) {
            REQUIRE(u(b,5)==int(e.job.sequence()));
            if(arm!=u(b,5)) { arm=u(b,5); result=1; ++actions; }
            else result=2;
        }
    }
    REQUIRE(e.job.state()=="done" && actions==30 && moves>7);
    std::cout<<"PASS 37 steps, "<<moves<<" waypoints, "<<actions<<" arm transactions\n";
}
