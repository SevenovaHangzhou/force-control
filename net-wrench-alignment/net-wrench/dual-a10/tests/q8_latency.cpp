#include "q8.hpp"
#include <chrono>
#include <cmath>
#include <vector>
#include <iostream>
using namespace la77;
int main(){
 for(int m=0;m<=1;m++){
  Q8 a;
  Sample s{};
  Six x{},y{};
  std::vector<double> dt;
  double sum=0;
  int first=0;
  for(int i=0;i<60000;i++){
   s.stamp+=2000000;s.counter+=2;
   if(m)s.q[0]=.1*std::sin(.02*i);
   bool on=i>=1000;
   double f=(i/1500)%2?38.:41.;
   if(on)x[2]=2*std::sin(2*3.141592653589793*f*i/500)+std::cos(4*3.141592653589793*f*i/500);
   const auto t=std::chrono::steady_clock::now();
   if(!a.run(s,x,on?7:0,y))return 2;
   const auto end=std::chrono::steady_clock::now();
   if(on){dt.push_back(std::chrono::duration<double,std::micro>(end-t).count());sum+=y[2];}
   if(!first && a.updates) first=2*(i-1000);
  }
  std::sort(dt.begin(),dt.end());
  std::cout<<(m?"moving":"static")<<" first_ms="<<first<<" P50/P95/P99/P999/Max_us";
  for(double p:{.5,.95,.99,.999,1.})std::cout<<" "<<dt[int(p*(dt.size()-1))];
  std::cout<<" sum="<<sum<<"\n";
 }
}