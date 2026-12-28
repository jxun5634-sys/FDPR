// Own bounded scheduling of BHA constructive seeds; no dataset/outcome cache.
#include "tier_direct_original.inc"
#include "tier_direct_complete.inc"
#include <memory>
#include <numeric>
using Fn=int(*)(int,int,const int*,int,int,int*,uint64_t*);
static Fn adaptfn=nullptr,oldfn=nullptr;
extern "C" __declspec(dllexport) void configure(Fn adapt,Fn old){adaptfn=adapt;oldfn=old;}
template<class Item,class Core> struct Context{
 std::vector<Item>a;std::unique_ptr<Core>core;bool axis;
 Context(int variant,int n,const int*d,int L,int W){reset(variant,n,d,L,W);}
 void reset(int variant,int n,const int*d,int L,int W){
  axis=variant&2;a.clear();a.reserve(n);
  for(int i=0;i<n;i++)a.push_back(variant&1?Item{d[2*i+1],d[2*i]}:Item{d[2*i],d[2*i+1]});
  int width=axis?L:W,height=axis?W:L;
  if(!core)core=std::make_unique<Core>(a,width,height);
  else {core->W=width;core->H=height;core->out.resize(n);core->un.clear();core->un.reserve(n);
   core->reset_simd();core->slack=width*height;for(auto t:a)core->slack-=t.area();}
 }

};
using OC=Context<original::Item,original::Core>;
using NC=Context<complete::Item,complete::Core>;
struct Workspace{std::unique_ptr<OC>o[4];std::unique_ptr<NC>c;std::vector<int>seeds;};
static Workspace& workspace(){thread_local Workspace value;return value;}
struct Runner{
 int n,L,W;const int*dims;std::vector<int>&seeds;
 OC*o[4]={};NC*c=nullptr;
 Runner(int n,const int*d,int L,int W):n(n),L(L),W(W),dims(d),seeds(workspace().seeds){
  seeds.clear();seeds.reserve(n);
  for(int i=0;i<n;i++){
   bool dup=false;for(int j:seeds)if(std::min(d[2*i],d[2*i+1])==std::min(d[2*j],d[2*j+1])&&std::max(d[2*i],d[2*i+1])==std::max(d[2*j],d[2*j+1])){dup=true;break;}
   if(!dup)seeds.push_back(i);
  }
  std::sort(seeds.begin(),seeds.end(),[&](int i,int j){
   int ai=d[2*i]*d[2*i+1],aj=d[2*j]*d[2*j+1];
   if(ai!=aj)return ai>aj;
   return std::max(d[2*i],d[2*i+1])>std::max(d[2*j],d[2*j+1]);
  });
 }
 template<class C> int run(C&ctx,int seed,int rot,int*out){
  auto&core=*ctx.core;
  if(!core.attempt(seed,rot))return 0;
  if constexpr(std::is_same_v<C,OC>){if(!original::valid(ctx.a,core.out,core.W,core.H))return -2;}
  else{if(!complete::valid(ctx.a,core.out,core.W,core.H))return -2;}
  for(int i=0;i<n;i++){auto p=core.out[i];out[4*i]=ctx.axis?p.x:p.y;out[4*i+1]=ctx.axis?p.y:p.x;out[4*i+2]=ctx.axis?p.w:p.h;out[4*i+3]=ctx.axis?p.h:p.w;}
  return 1;
 }
 int attempt(int code,int*out){
  if(code>=1000){int m=code-1000;uint64_t ns;
   if(m>=0&&m<4&&adaptfn)return adaptfn(m,n,dims,L,W,out,&ns);
   if(m>=4&&m<15&&oldfn)return oldfn(m-4,n,dims,L,W,out,&ns);
   return -4;
  }
  if(code<0||code>=640)return -4;
  int group=code/128,rank=(code%128)/2,rot=code%2;
  if(rank>=(int)seeds.size())return 0;
  int id=seeds[rank];if(rot&&dims[2*id]==dims[2*id+1])return 0;
  if(group<4){if(!o[group]){auto&slot=workspace().o[group];
    if(!slot)slot=std::make_unique<OC>(group,n,dims,L,W);else slot->reset(group,n,dims,L,W);o[group]=slot.get();}
   return run(*o[group],id,rot,out);}
  if(!c){auto&slot=workspace().c;if(!slot)slot=std::make_unique<NC>(2,n,dims,L,W);else slot->reset(2,n,dims,L,W);c=slot.get();}
  return run(*c,id,rot,out);
 }
};
extern "C" __declspec(dllexport) int schedule_pack(const int*codes,int count,int n,const int*dims,int L,int W,int*out,uint64_t*ns){
 auto start=std::chrono::steady_clock::now();int status=0;
 if(n<1||n>256||count<1||count>700||L<=0||W<=0)return -1;
 try{Runner runner(n,dims,L,W);for(int j=0;j<count;j++){status=runner.attempt(codes[j],out);if(status)break;}}catch(...){status=-3;}
 *ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();return status;
}
extern "C" __declspec(dllexport) int attempt_catalog(int n,const int*dims,int L,int W,int*flags,uint64_t*times){
 if(n<1||n>256||L<=0||W<=0)return -1;
 try{Runner runner(n,dims,L,W);int out[1024];
  for(int code=0;code<640;code++){
   auto start=std::chrono::steady_clock::now();flags[code]=runner.attempt(code,out);
   times[code]=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();
   if(flags[code]<0)return flags[code];
  }
 }catch(...){return -3;}return 1;
}
