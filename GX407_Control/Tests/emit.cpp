/** @file emit.cpp
 *  @brief 从电脑上实际 ROS 2 任务规划器取得双轮搬运顺序。
 */
#include "mission.hpp"
#include <map>
#include <iostream>
int main() {
    std::map<std::string,int> op{{"pick",1},{"place",2},{"retrieve",3},
                                {"store",4},{"stack",5},{"retract",6}};
    int id=0;
    for(auto s:gx::plan("156+123+516+231")) {
        ++id;
        if(s.action!="arrive")
            std::cout<<id<<' '<<s.slot+256*s.ring<<' '<<op.at(s.action)+256*s.lap<<'\n';
    }
    return id==37?0:1;
}
