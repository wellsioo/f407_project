#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <queue>
#include <vector>
#include <string>
namespace gx {
using B=std::vector<uint8_t>;
inline unsigned u(const B&b,int i){return b.at(i)+256u*b.at(i+1);}
inline int si(const B&b,int i){return int16_t(u(b,i));}
inline uint32_t seq(const B&b){return u(b,0)|(u(b,2)<<16);}
inline void put(B&b,unsigned v){b.push_back(v&255);b.push_back(v>>8);}
inline uint16_t crc(const B&b,size_t n){
 uint16_t c=65535;
 for(size_t i=0;i<n;i++){c^=unsigned(b[i])<<8;for(int j=0;j<8;j++)c=(c<<1)^((c&32768)?0x1021:0);}
 return c;
}
inline B wire(int op,unsigned n,B p={}){
 B b={76,82,6,1,uint8_t(op)};put(b,n);put(b,p.size());
 b.insert(b.end(),p.begin(),p.end());put(b,crc(b,b.size()));
 B a{1};size_t k=0;
 for(auto v:b){if(!v){k=a.size();a.push_back(1);}else{a[k]++;a.push_back(v);}}
 a.push_back(0);return a;
}
struct Decoder{
 B buf;unsigned bad=0;bool discard=false;
 template<class F>void feed(uint8_t x,F fn){
  if(x){if(buf.size()>=236)discard=true;else buf.push_back(x);return;}
  B a;a.swap(buf);
  if(discard){bad++;discard=false;return;}
  B b;
  for(size_t i=0;i<a.size();){
   size_t e=i+a[i];if(e>a.size()){bad++;return;}
   b.insert(b.end(),a.begin()+i+1,a.begin()+e);i=e;if(i<a.size())b.push_back(0);
  }
  if(b.size()<11||u(b,0)!=0x524c||b[2]!=6||b[3]!=1||u(b,7)+11!=b.size()||u(b,b.size()-2)!=crc(b,b.size()-2)){bad++;return;}
  fn(b[4],B(b.begin()+9,b.end()-2));
 }
};
struct P{double x=0,y=0;int q=0;};
struct Cloud{
 uint32_t id=0;bool open=false;double hz=0;std::vector<P> p;
 bool add(int t,const B&b){
  if(t==132&&b.size()==14){
   id=seq(b);hz=u(b,8)*0.1;p.assign(u(b,10),P{0,0,-1});open=true;return false;
  }
  if(!open||b.size()<7||id!=seq(b)){open=false;return false;}
  if(t==133){
   unsigned off=u(b,4);
   if(off+b[6]>p.size()||b.size()!=7u+5u*b[6]){open=false;return false;}
   for(unsigned i=0;i<b[6];++i){
    auto &v=p[off+i];int j=7+5*i;
    P r{double(si(b,j)),double(si(b,j+2)),b[j+4]};
    if(v.q!=-1&&(v.x!=r.x||v.y!=r.y||v.q!=r.q)){open=false;return false;}
    v=r;
   }return false;
  }
  open=false;
  return t==134&&b.size()==9&&u(b,4)==p.size()&&!b[6]&&std::all_of(p.begin(),p.end(),[](P v){return v.q>=0;});
 }
};
struct FP{
 B buf;int last=-1;
 template<class F>void feed(uint8_t v,F fn){
  buf.push_back(v);if(buf.size()<14)return;
  if(buf[0]!='F'||buf[1]!='P'||buf[2]!=1||u(buf,12)!=crc(buf,12)){buf.erase(buf.begin());return;}
  if(int(u(buf,3))!=last){
   last=u(buf,3);fn(P{double(si(buf,5)),double(si(buf,7)),int(u(buf,9))},buf[11]==1&&u(buf,5)<=2400&&u(buf,7)<=2400&&u(buf,9)<36000);
  }buf.clear();
 }
};
inline B reply(unsigned n,P p,bool ok){
 B b={'F','P',2};put(b,n);put(b,ok?std::lround(p.x):0);put(b,ok?std::lround(p.y):0);put(b,0);
 b.push_back(ok);put(b,crc(b,b.size()));return b;
}
inline P rotate(P p,double a){return {p.x*cos(a)-p.y*sin(a),p.x*sin(a)+p.y*cos(a),p.q};}
inline double dist(P a,P b){return hypot(a.x-b.x,a.y-b.y);}
inline std::vector<P> plan(P start,P goal,const std::vector<P>&obs,double r){
 auto inside=[&](P a){return a.x>=r&&a.y>=r&&a.x<=2400-r&&a.y<=2400-r;};
 auto free=[&](P a,P b){
  if(!inside(a)||!inside(b))return false;
  double dx=b.x-a.x,dy=b.y-a.y,d=dx*dx+dy*dy;
  for(auto o:obs){
   double f=d?std::clamp(((o.x-a.x)*dx+(o.y-a.y)*dy)/d,0.,1.):0;
   double x=o.x-a.x-dx*f,y=o.y-a.y-dy*f;
   if(x*x+y*y<=r*r)return false;
  }return true;
 };
 if(!free(start,start)||!free(goal,goal))return {};
 using Q=std::pair<double,int>;std::priority_queue<Q,std::vector<Q>,std::greater<Q>> queue;
 std::array<double,626> g;g.fill(1e10);std::array<int,626> prev{};
 auto pos=[&](int i){return i==625?start:P{100.*(i/25),100.*(i%25)};};
 g[625]=0;prev[625]=-1;queue.push({dist(start,goal),625});
 while(!queue.empty()){
  auto [cost,i]=queue.top();queue.pop();P a=pos(i);
  if(cost>g[i]+dist(a,goal)+1e-6)continue;
  if(free(a,goal)){
   std::vector<P> line{goal};
   for(int j=i;j>=0;j=prev[j])line.push_back(pos(j));
   std::reverse(line.begin(),line.end());return line;
  }
  for(int x=-1;x<=1;x++)for(int y=-1;y<=1;y++){
   int h=int(round(a.x/100))+x,k=int(round(a.y/100))+y;
   if(h<0||k<0||h>24||k>24)continue;
   int j=h*25+k;P b=pos(j);double c=g[i]+dist(a,b);
   if(c<g[j]&&free(a,b)){prev[j]=i;g[j]=c;queue.push({c+dist(b,goal),j});}
  }
 }return {};
}
}
