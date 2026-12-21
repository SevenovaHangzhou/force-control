#pragma once
#include "pipeline.hpp"
#include <algorithm>
#include <cmath>

namespace la77 {
// Observation only. All workspaces are fixed-size. No ROS calls from the learner.
struct Q8 {
  static constexpr double pi=3.141592653589793, fs=500, quality=8;
  using Lines=Vec<3>;
  struct Section {
    double b{},a{},c{};
    Six u{},v{};
    void init(double f,const Six &x) {
      b=1/(1+std::tan(pi*f/(fs*quality)));
      a=-2*b*std::cos(2*pi*f/fs); c=2*b-1;
      for(int i=0;i<6;i++){u[i]=(1-b)*x[i];v[i]=(b-c)*x[i];}
    }
    void step(Six &x) {
      for(int i=0;i<6;i++){
        const double y=b*x[i]+u[i];
        u[i]=a*(x[i]-y)+v[i]; v[i]=b*x[i]-c*y; x[i]=y;
      }
    }
  };
  struct Bank {
    Lines hz{};
    Section sec[3];
    void init(const Lines &f,const Six &x){
      hz=f;for(int i=0;i<3;i++)if(f[i])sec[i].init(f[i],x);
    }
    Six step(Six x){
      for(int i=0;i<3;i++)if(hz[i])sec[i].step(x);
      return x;
    }
  } bank,next;
  int fade{},pos{},count{},mode=-1,still{},hold{},votes{},tick{};
  Ns last{},phase{},off_t{};
  int64_t counter{};
  bool moving{},on{};
  Lines pending{};
  Seven anchor{},off_q{};
  double lift{},off_lift{};
  Six ring[500]{},prev{};
  double off[102]{}, spectrum[102]{};
  Lines snapshot[500]{};
  int scan_bin{},fast_left{};
  uint64_t background_scans{},full_scans{},bounded_scans{};
  const char *learning="WAIT";
  const char *execution="WAIT";
  uint64_t updates{},filtered{},gaps{};
  void reset(){
    on=false;mode=-1;last=off_t=0;moving=false;
    fast_left=scan_bin=fade=pos=count=still=hold=votes=tick=0;
    learning=execution="WAIT"; bank.hz={};
  }
  static bool changed(const Sample&s,const Seven&q,double h){
    if(std::abs(s.lift-h)>.001)return true;
    for(int j=0;j<7;j++)if(std::abs(s.q[j]-q[j])>.001)return true;
    return false;
  }
  const Six &ago(int i) const {return ring[(pos+499-i)%500];}
  // Hann-windowed Goertzel. The input is always unfiltered.
  double power(int k,int len) const {
    const double a=2*std::cos(2*pi*k/fs);
    Lines u{},v{};

    for(int i=0;i<len;i++){
      const auto &x=snapshot[i];
      for(int j=0;j<3;j++){
        double z=x[j]+a*u[j]-v[j];v[j]=u[j];u[j]=z;
      }
    }
    double p=0;
    for(int j=0;j<3;j++)p+=u[j]*u[j]+v[j]*v[j]-a*u[j]*v[j];
    return std::max(0.,p)*16/(len*len);
  }
  void capture(int len) {
    static const auto hann=[]{
      std::array<double,500> w{};
      for(int i=0;i<500;i++)w[i]=.5-.5*std::cos(2*pi*i/500);
      return w;
    }();
    for(int i=0;i<len;i++){
      const auto &x=ago(i);
      const double w=hann[i*(500/len)];
      for(int j=0;j<3;j++)snapshot[i][j]=(x[j]-ago(0)[j])*w;
    }
  }
  bool impulse()const{
    if(count<125)return false;
    Six lo{},hi{};
    for(int b=0;b<5;b++){
      Six mean{};
      for(int i=0;i<25;i++)for(int j=0;j<6;j++)mean[j]+=ago(25*b+i)[j]/25;
      for(int j=0;j<6;j++){
        lo[j]=b?std::min(lo[j],mean[j]):mean[j];hi[j]=b?std::max(hi[j],mean[j]):mean[j];
        if(hi[j]-lo[j]>(j<3?6.:1.))return true;
      }
    }
    return false;
  }
  void learn(const Sample&s){
    // Full scans are spread across ordinary samples. A transition cancels
    // unfinished background work, never the filtering bank.
    if(hold || fade || count<125){scan_bin=0;return;}
    const bool steady=still>=500 && !moving && count==500;
    const bool full=steady && ((!on && mode==0) ||
         (on && off_t && s.stamp-off_t<300000000000LL && !changed(s,off_q,off_lift)));
    auto &p=spectrum;
    if(full){
      if(!scan_bin) {
        if(tick%(on?50:250))return;
        capture(500);scan_bin=19;
      }
      const int stop=std::min(102,scan_bin+4);
      while(scan_bin<stop){p[scan_bin]=power(scan_bin,500);++scan_bin;}
      if(scan_bin<102)return;
      scan_bin=0;
      if(!on){
        std::copy_n(p,102,off);
        ++background_scans;off_q=s.q;off_lift=s.lift;off_t=s.stamp;
        return;
      }
      ++full_scans;
    }else{
      scan_bin=0;
      if(!on || tick%(fast_left?25:50))return;
      ++bounded_scans;
      const int span=fast_left?125:250;
      capture(span);
      for(int k=20;k<100;++k)
        if((k>=36&&k<=43)||(k>=75&&k<=83)||k%5==0)p[k]=power(k,span);
    }
    std::array<double,81> noise{};
    int n=0;
    for(int k=20;k<=100;k++)if(full || (k%5==0 && k!=40 && k!=80 && k!=100))noise[n++]=p[k];
    std::nth_element(noise.begin(),noise.begin()+n/2,noise.begin()+n);
    const double minp=std::max(.0144,9*noise[n/2]);
    Lines f=bank.hz;
    auto peak=[&](int low,int high){
      int best=0;
      for(int k=low;k<=high;k++){
        if(p[k]<=minp || p[k]<p[k-1] || p[k]<p[k+1])continue;
        if(full && p[k]<4*std::max({off[k-1],off[k],off[k+1]}))continue;
        if(low==20 && (std::abs(k-f[0])<4||std::abs(k-f[1])<6))continue;
        if(p[k]>p[best])best=k;
      }
      if(!best)return 0.;
      double l=std::log(p[best-1]+1e-16),m=std::log(p[best]+1e-16),r=std::log(p[best+1]+1e-16);
      return best+std::clamp(.5*(l-r)/std::min(-1e-10,l-2*m+r),-.5,.5);
    };
    const double first=peak(37,42), second=peak(76,82);
    if(first)f[0]=first;
    if(second)f[1]=second;
    if(full)f[2]=peak(20,100);
    if(!first&&!second&&!full){votes=0;return;}
    double distance=0,drift=0;
    for(int j=0;j<3;j++){
      distance=std::max(distance,std::abs(bank.hz[j]-f[j]));
      drift=std::max(drift,std::abs(pending[j]-f[j]));
    }
    if(distance<.20){votes=0;return;}
    votes=(votes && drift<.65)?votes+1:1; pending=f;
    if(votes<2)return;
    votes=0;
    next.init(f,ago(99));
    for(int i=99;i>=0;i--)next.step(ago(i));
    fade=40;
  }
  // PLC bits: pump=4, left valve=2, right valve=1. Unknown invalidates output.
  bool run(const Sample&s,const Six&x,int plc,Six&y){
    if(plc<0 || plc>7 || s.stamp<=0){reset();return false;}
    for(double v:x)if(!std::isfinite(v)){reset();return false;}
    if(last && (s.counter-counter!=2 || std::abs(s.stamp-last-2000000)>1100000 ||
        std::abs(s.stamp-s.counter*1000000-phase)>1100000)){
      ++gaps; reset();return false;
    }
    if(!last || tick%250==0)phase=s.stamp-s.counter*1000000;
    bool was=on;on=plc&4;
    if(!last){anchor=s.q;lift=s.lift;}
    if(fast_left)--fast_left;
    if(changed(s,anchor,lift)){
      if(!moving)fast_left=750;
      anchor=s.q;lift=s.lift;moving=true;still=0;
    }else {still=std::min(still+1,500);if(still>=125)moving=false;}
    if(last)for(int j=0;j<6;j++)if(std::abs(x[j]-prev[j])>(j<3?6.:1.))hold=125;
    prev=x;last=s.stamp;counter=s.counter;
    if(mode!=plc){
      mode=plc;scan_bin=count=tick=votes=0;fast_left=750;
      if(!on){fade=0;bank.hz={};}
      else if(!was)bank.init({39.5,79,0},x);
    }
    ring[pos]=x;pos=(pos+1)%500;count=std::min(500,count+1);
    if(hold)--hold;
    tick=(tick+1)%1000; if(tick%25==0 && impulse())hold=25;
    if(hold)votes=0;
    learning=hold?"FROZEN":!on?"OFF_REFERENCE":moving?"BOUNDED":"STATIC";
    learn(s);
    if(!on){execution="BYPASS";y=x;return true;}
    execution=fade?"BLEND":"FILTER";
    y=bank.step(x);
    if(fade){
      auto v=next.step(x);double w=(41-fade)/40.;
      for(int i=0;i<6;i++)y[i]+=w*(v[i]-y[i]);
      if(!hold && !--fade){bank=next;++updates;}
    }
    ++filtered;return true;
  }
};
}
