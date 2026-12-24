/**
 * @file executor.hpp
 * @brief 任务、雷达路径及主控回执在同一线程中处理。
 */
#pragma once
#include "core.hpp"
#include "mission.hpp"
#include <sstream>

namespace gx {
struct Executor {
    Mission job;
    std::map<std::string,P> stations;
    B input;
    int flags=0, arm_id=0, arm_state=0, stable=0, last_seq=-1;
    int check_heading=0;
    bool issued=false, running=false, locked=false;
    double feedback=-1;
    P anchor;
    uint16_t seq=0;

    /// @brief 独立解析 FP5，FP1 由原定位模块解析。
    void receive(uint8_t byte, double now) {
        input.push_back(byte);
        if (input.size()<14) return;
        if (input[0]!='F' || input[1]!='P' || crc(input,12)!=u(input,12)) {
            input.erase(input.begin());
            return;
        }
        if (input[2]==5 && last_seq!=int(u(input,3))) {
            last_seq=u(input,3);
            arm_id=u(input,5);
            arm_state=u(input,7);
            flags=input[11];
            check_heading=u(input,9);
            feedback=now;
        }
        input.clear();
    }

    std::string status() const {
        std::ostringstream o;
        o << (locked ? "fault" : issued ? "executing" : job.state()) << " " << job.sequence();
        if (const auto* s=job.current())
            o << " " << s->action << " " << s->station << " " << s->lap
              << " " << s->slot << " " << s->color << " " << s->ring;
        return o.str();
    }

    B packet(int type=3,int x=0,int y=0,int angle=0,bool enable=false) {
        B b={'F','P',uint8_t(type)};
        put(b,seq++); put(b,x); put(b,y); put(b,angle);
        b.push_back(enable);
        put(b,crc(b,b.size()));
        return b;
    }

    B abort() { locked=true; return packet(); }

    /// @brief 100 ms 周期。无路径、失联或主控异常即撤销执行许可。
    B update(double now, bool healthy, P car, const std::vector<P>& path) {
        int64_t ms=static_cast<int64_t>(now*1000);
        job.tick(ms);
        const Step* s=job.current();
        if (locked || !s) { issued=false; return packet(); }
        if (!healthy || feedback<0 || now-feedback>.18 || (flags&23)!=3 ||
            arm_state==3 || path.size()<2 || !stations.count(s->station))
            return abort();
        if (!running && (arm_id || arm_state)) return abort();
        running=true;
        const P target=stations.at(s->station);
        if (dist(path.back(),target)>1 || dist(path.front(),car)>5) return abort();
        bool near=dist(car,target)<=12 && std::abs(std::remainder(car.q-target.q,36000.))<=180;
        if (s->action=="arrive") {
            if (!near) {
                stable=0;
                const auto& p=path[1];
                return packet(3,std::lround(p.x),std::lround(p.y),target.q,true);
            }
            if ((flags&8) || dist(anchor,car)>3 ||
                std::abs(std::remainder(car.q-anchor.q,36000.))>50) {
                stable=0;
                anchor=car;
            } else if (++stable>=5) {
                job.complete(job.sequence(),true,ms);
                stable=0;
            }
            return packet();
        }
        if (!near || (flags&8)) return abort();
        if (!issued && !job.ready()) return packet();
        int id=int(job.sequence());
        if (arm_id>id || (!issued && arm_id==id)) return abort();
        if (issued && arm_id==id && arm_state==2) {
            job.complete(id,true,ms);
            issued=false;
            return packet();
        }
        static const std::map<std::string,int> op{
            {"pick",1},{"place",2},{"retrieve",3},{"store",4},{"stack",5},{"retract",6}};
        if (!op.count(s->action)) return abort();
        job.begin_action();
        issued=true;
        return packet(4,id,s->slot+256*s->ring,op.at(s->action)+256*s->lap,true);
    }

    bool drive_check_ready(double now) const {
        return feedback >= 0 && now-feedback < .18 && (flags&23)==19 && check_heading<36000;
    }
};
} // namespace gx
