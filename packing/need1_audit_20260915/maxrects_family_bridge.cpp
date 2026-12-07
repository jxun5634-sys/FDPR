// Generated reset-on-call scratch buffers.
#include "../native_goal_20260915/workspace_MaxRects.h"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <vector>
extern "C" __declspec(dllexport) int fast_pack(int method,int n,const int*dims,int L,int W,int*out,uint64_t*ns){
 auto start=std::chrono::steady_clock::now();int status=0;
 if((method<0||method>4)||n<1||n>256||L<1||W<1||L>4096||W>4096)return -1;
 try{
  thread_local std::vector<rbp::RectSize>items;items.clear();items.reserve(n);
  thread_local std::vector<std::pair<int,int>>expected,actual;expected.clear();actual.clear();expected.reserve(n);actual.reserve(n);
  for(int i=0;i<n;i++){int a=dims[2*i],b=dims[2*i+1];if(a<1||b<1)return -1;items.push_back({a,b});expected.emplace_back(std::min(a,b),std::max(a,b));}
  thread_local rbp::MaxRectsBinPack bin;bin.Init(L,W,true);
  thread_local std::vector<rbp::Rect>coords;coords.clear();coords.reserve(n);bin.Insert(items,coords,static_cast<rbp::MaxRectsBinPack::FreeRectChoiceHeuristic>(method));
  if(coords.size()==n){
   for(int i=0;i<n;i++){
    auto p=coords[i];if(p.x<0||p.y<0||p.width<=0||p.height<=0||p.x+p.width>L||p.y+p.height>W)return -2;
    actual.emplace_back(std::min(p.width,p.height),std::max(p.width,p.height));
    for(int j=0;j<i;j++){auto q=coords[j];if(p.x<q.x+q.width&&q.x<p.x+p.width&&p.y<q.y+q.height&&q.y<p.y+p.height)return -2;}
    out[4*i]=p.x;out[4*i+1]=p.y;out[4*i+2]=p.width;out[4*i+3]=p.height;
   }
   std::sort(actual.begin(),actual.end());std::sort(expected.begin(),expected.end());if(actual!=expected)return -2;status=1;
  }
 }catch(...){return -3;}
 *ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();return status;
}
