#pragma once
#include "pipeline.hpp"
#include <algorithm>
#include <cmath>

namespace la77 {
// One independent bank per arm. All workspaces are fixed-size. No ROS calls from the learner.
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
  double spectrum[102]{};
  Lines snapshot[500]{};
  int scan_bin{},fast_left{};
  uint64_t background_scans{},full_scans{},bounded_scans{};
  const char *learning="WAIT";
  const char *execution="WAIT";
  uint64_t updates{},filtered{},gaps{};
  // Each arm has its own session-local OFF spectra and ON peaks. No file IO.
  struct Ref {
    Seven q{}; double lift{}; Ns stamp{};
    std::array<double,102> bg{};
    std::array<double,4> hz{};
  };
  std::array<Ref,16> library{};
  int evidence{-1}, candidate_slot{-2}, third_votes{}, misses{}, warm{};
  double anchor3{}, candidate3{}, requested3{};
  Ns trusted{};
  uint64_t hits{}, locks{}, follows{}, rejects{}, freezes{};
  const char *third="WAIT";
  static constexpr Ns ttl=300000000000LL;
  bool fresh(const Ref&r,const Sample&s) const {
    return r.stamp>0 && s.stamp>=r.stamp && s.stamp-r.stamp<ttl;
  }
  int nearest(const Sample&s,bool exact) const {
    int best=-1; double loss=1e9;
    for(int i=0;i<16;++i){
      const Ref&r=library[i];
      if(!fresh(r,s) || (!exact && !r.hz[mode&3]))continue;
      double dq=0;
      for(int j=0;j<7;++j)dq=std::max(dq,std::abs(r.q[j]-s.q[j]));
      const double dh=std::abs(r.lift-s.lift);
      if(dq>(exact?.001:.035) || dh>(exact?.001:.01))continue;
      const double cost=dq+dh*3;
      if(cost<loss){loss=cost;best=i;}
    }
    return best;
  }
  void save_off(const Sample&s){
    int i=nearest(s,true);
    if(i<0){
      i=0;
      for(int j=1;j<16;++j)if(library[j].stamp<library[i].stamp)i=j;
      library[i]=Ref{};
    }
    auto&r=library[i];r.q=s.q;r.lift=s.lift;r.stamp=s.stamp;
    std::copy_n(spectrum,102,r.bg.begin());

  }
  void forget3(){
    evidence=-1;third_votes=misses=0;candidate3=requested3=anchor3=0;trusted=0;third="WAIT";
  }
  // Bounded tracking: only near a paired spectral line. A large unrelated peak
  // cannot pull a center away by a succession of small moves.
  void seek3(const Sample&s, bool full,int slot, double minp,const Lines&f){
    if(!full && (!anchor3 || s.stamp-trusted>=ttl)){
      forget3();
      int i=nearest(s,false);
      if(i<0){third="NO_REFERENCE";return;}
      evidence=i;anchor3=library[i].hz[mode&3];trusted=library[i].stamp;++hits;
    }

    if(candidate_slot!=slot){candidate_slot=slot;third_votes=0;}
    if(!full && count<250){third="COLLECT";return;}
    const int lo=full?20:std::max(20,int(std::ceil(anchor3-5.)));
    const int hi=full?100:std::min(100,int(std::floor(anchor3+5.)));
    if(!full){
      capture(250);
      for(int k=lo-1;k<=hi+1;k++)spectrum[k]=power(k,250);
    }
    double best=0,score=0;
    for(int k=lo;k<=hi;++k){
      double p=spectrum[k];
      if(p<=minp || p<=spectrum[k-1] || p<spectrum[k+1])continue;
      double a=std::log(spectrum[k-1]+1e-16),b=std::log(p),c=std::log(spectrum[k+1]+1e-16);
      double h=k+std::clamp(.5*(a-c)/std::min(-1e-10,a-2*b+c),-.5,.5);
      if(h<20 || h>100 || std::abs(h-f[0])<5 || std::abs(h-f[1])<7)continue;
      if(!full && std::abs(h-anchor3)>5.)continue;
      const int ref=full?slot:evidence;
      if(ref>=0){
        const auto&bg=library[ref].bg;
        if(p<4*std::max({bg[k-1],bg[k],bg[k+1]}))continue;
      }
      if(p>score){score=p;best=h;}
    }
    if(!best){
      ++rejects;third_votes=0;
      if(++misses>=5){requested3=0;third="SUSPENDED";}
      else third="NO_PEAK";
      return;
    }
    misses=0;
    third_votes=(third_votes && std::abs(best-candidate3)<.65)?std::min(3,third_votes+1):1;
    candidate3=best;
    if(third_votes<3){third="CONFIRM";return;}
    if(bank.hz[2] && std::abs(best-bank.hz[2])>5.){
      // A different line requires a clean handover, never sweep through intermediate frequencies.
      requested3=0;third="REACQUIRE";return;
    }
    if(full){
      evidence=slot;auto&r=library[slot];r.hz[mode&3]=best;
      trusted=r.stamp;anchor3=best;third="PAIRED";++locks;
    }else{third="LOCAL";++follows;}
    const double at=bank.hz[2];
    requested3=at?at+std::clamp(best-at,-.6,.6):best;
    if(std::abs(requested3-f[0])<5 || std::abs(requested3-f[1])<7)requested3=0;
  }


  void reset(){
    forget3();warm=0;
    for(auto&r:library)r.stamp=0;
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
    const bool steady=still>=500 && !moving && count==500 && !warm;
    const int paired=(steady && on)?nearest(s,true):-1;
    const bool full=steady && ((!on && mode==0) || paired>=0);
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
        if(warm)return;
        save_off(s);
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
        if(full){
          const auto&off=library[paired].bg;
          if(p[k]<4*std::max({off[k-1],off[k],off[k+1]}))continue;
        }

        if(p[k]>p[best])best=k;
      }
      if(!best)return 0.;
      double l=std::log(p[best-1]+1e-16),m=std::log(p[best]+1e-16),r=std::log(p[best+1]+1e-16);
      return best+std::clamp(.5*(l-r)/std::min(-1e-10,l-2*m+r),-.5,.5);
    };
    const double first=peak(37,42), second=peak(76,82);
    if(first)f[0]=first;
    if(second)f[1]=second;
    if(!warm)seek3(s,full,paired,minp,f);
    f[2]=requested3;
    if(!first&&!second&&!full && std::abs(f[2]-bank.hz[2])<.2){votes=0;return;}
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
    if(plc<0 || plc>7 || s.stamp<=0 || !std::isfinite(s.lift)){reset();return false;}
    for(double q:s.q)if(!std::isfinite(q)){reset();return false;}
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
      if(!moving){
        fast_left=750;third_votes=scan_bin=0;
        if(requested3!=bank.hz[2])votes=0;
        if(fade && next.hz[2]!=bank.hz[2])fade=0;
        requested3=bank.hz[2];
      }
      anchor=s.q;lift=s.lift;moving=true;still=0;
    }else {still=std::min(still+1,500);if(still>=125)moving=false;}
    if(last)for(int j=0;j<6;j++)if(std::abs(x[j]-prev[j])>(j<3?6.:1.))hold=125;
    prev=x;last=s.stamp;counter=s.counter;
    if(mode!=plc){
      mode=plc;scan_bin=count=tick=votes=0;fast_left=750;
      if(!on || (fade && next.hz[2]!=bank.hz[2]))fade=0;
      third_votes=misses=0;
      if(!was || !on)forget3();
      else {
        requested3=0;third="RECHECK_VALVE";
        int i=nearest(s,false);
        if(i>=0){evidence=i;trusted=library[i].stamp;anchor3=library[i].hz[mode&3];++hits;}
      }
      if(!on){bank.hz={};}
      else if(!was)bank.init({39.5,79,0},x);
    }
    ring[pos]=x;pos=(pos+1)%500;count=std::min(500,count+1);
    if(hold)--hold;
    tick=(tick+1)%1000; if(tick%25==0 && impulse())hold=std::max(hold,25);
    if(hold){
      ++freezes;votes=third_votes=0;third="FROZEN";warm=250;
      // The third tracker waits for a clean window; pump lines use their original cadence.
      requested3=bank.hz[2];
    }else if(warm){--warm; third="SETTLE";}
    learning=hold?"FROZEN":!on?"OFF_REFERENCE":moving?"BOUNDED":"STATIC";
    learn(s);
    if(!on){third="PUMP_OFF";execution="BYPASS";y=x;return true;}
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
