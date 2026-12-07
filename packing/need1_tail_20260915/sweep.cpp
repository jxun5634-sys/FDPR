// Generated traversal-equivalent lazy repair.
// Generated reusable scratch buffers; no decision cache.
// Generated exact blocker-mask acceleration.
// Own bounded relocation: at most two blockers, all positive layouts validated.
#include "../need1_audit_20260915/tier_direct_scheduled.inc"
#include <bit>
namespace refit{
struct R{int x=0,y=0,w=0,h=0;};
using Rows=std::array<uint64_t,64>;
static uint64_t bits(int n){return n==64?~uint64_t(0):(uint64_t(1)<<n)-1;}
static bool overlap(R p,R q){return p.x<q.x+q.w&&q.x<p.x+p.w&&p.y<q.y+q.h&&q.y<p.y+p.h;}
static void put(Rows&rows,R p,bool add){uint64_t b=bits(p.w)<<p.x;for(int y=p.y;y<p.y+p.h;y++){if(add)rows[y]|=b;else rows[y]&=~b;}}
static int positions(const Rows&rows,int w0,int h0,int W,int H,R*out,int cap){
 int count=0;
 for(int rot=0;rot<2;rot++){
  int w=rot?h0:w0,h=rot?w0:h0;if(w>W||h>H||(rot&&w==h))continue;
  for(int y=0;y+h<=H;y++){
   uint64_t taken=0;for(int yy=y;yy<y+h;yy++)taken|=rows[yy];
   uint64_t free=(~taken)&bits(W);int span=1;
   while(span*2<=w){free&=free>>span;span*=2;}
   if(w>span)free&=free>>(w-span);
   free&=bits(W-w+1);
   while(free){int x=std::countr_zero(free);free&=free-1;out[count++]={x,y,w,h};if(count==cap)return count;}
  }
 }return count;
}
static bool valid(int n,const int*d,const std::vector<R>&out,int W,int H){
 for(int i=0;i<n;i++){auto p=out[i];int w=d[2*i],h=d[2*i+1];
  if(p.x<0||p.y<0||p.w<=0||p.h<=0||p.x+p.w>W||p.y+p.h>H||!((p.w==w&&p.h==h)||(p.w==h&&p.h==w)))return false;
  for(int j=0;j<i;j++)if(overlap(p,out[j]))return false;
 }return true;
}
static bool repair_small(int n,const int*d,std::vector<R>&out,int missing,int W,int H,int maxblock){
 if(W>64||H>64||W<=0||H<=0)return false;
 Rows base{};for(auto p:out)if(p.w){if(p.x<0||p.y<0||p.x+p.w>W||p.y+p.h>H)return false;
  uint64_t b=bits(p.w)<<p.x;for(int y=p.y;y<p.y+p.h;y++)if(base[y]&b)return false;put(base,p,true);
 }
 uint32_t seen[32]={};int repeats[32]={},distinct=0,trials=0;
 R p0[256],p1[256];int first=positions(base,d[2*missing],d[2*missing+1],W,H,p0,1);
 if(first){out[missing]=p0[0];return true;}
 // Exact masks materialized only when their row is visited.
 std::array<std::array<uint32_t,4096>,2>blocked;
 std::array<uint32_t,4225>events;
 for(int wanted=1;wanted<=maxblock;wanted++)for(int rot=0;rot<2;rot++){
  int w=d[2*missing+rot],h=d[2*missing+1-rot];if(w>W||h>H||(rot&&w==h))continue;
  int nx=W-w+1,ny=H-h+1,stride=nx+1;
  uint32_t previous[64]={};
  if(wanted==1){
   std::fill(events.begin(),events.begin()+stride*(ny+1),0);
   for(int j=0;j<n;j++){auto q=out[j];if(!q.w)continue;
    int xl=std::max(0,q.x-w+1),xr=std::min(W-w,q.x+q.w-1);
    int yl=std::max(0,q.y-h+1),yr=std::min(H-h,q.y+q.h-1);
    if(xl>xr||yl>yr)continue;uint32_t bit=1u<<j;
    events[yl*stride+xl]^=bit;events[yl*stride+xr+1]^=bit;
    events[(yr+1)*stride+xl]^=bit;events[(yr+1)*stride+xr+1]^=bit;
   }
  }
  for(int y=0;y+h<=H;y++){
   if(wanted==1){uint32_t prefix=0;
    for(int x=0;x<nx;x++){prefix^=events[y*stride+x];previous[x]^=prefix;blocked[rot][y*64+x]=previous[x];}
   }
   for(int x=0;x+w<=W;x++){
   R p{x,y,w,h};uint32_t mask=blocked[rot][y*64+x];int nb=std::popcount(mask),blockers[2];
   if(nb!=wanted)continue;
   blockers[0]=std::countr_zero(mask);if(nb==2)blockers[1]=std::countr_zero(mask&(mask-1));
   int si=0;while(si<distinct&&seen[si]!=mask)si++;
   if(si==distinct){if(distinct==32)return false;seen[distinct++]=mask;}
   if(repeats[si]>=2)continue;repeats[si]++;
   if(trials++>=32)return false;
   Rows rows=base;for(int j=0;j<nb;j++)put(rows,out[blockers[j]],false);put(rows,p,true);
   int a=blockers[0],b=nb==2?blockers[1]:-1;
   int na=positions(rows,d[2*a],d[2*a+1],W,H,p0,nb==1?1:256);if(!na)continue;
   if(nb==1){out[missing]=p;out[a]=p0[0];return true;}
   int nbb=positions(rows,d[2*b],d[2*b+1],W,H,p1,256);if(!nbb)continue;
   int checked=0;for(int i=0;i<na;i++)for(int j=0;j<nbb;j++){
    if(++checked>2048)goto next_position;
    if(!overlap(p0[i],p1[j])){out[missing]=p;out[a]=p0[i];out[b]=p1[j];return true;}
   }
   next_position:;
  }}
 }return false;
}
#include "large_repair.inc"
static std::array<std::vector<R>,5>& partial_buffers(){thread_local std::array<std::vector<R>,5>p;return p;}
static std::vector<R>& repair_buffer(){thread_local std::vector<R>p;return p;}
struct RR:Runner{
 std::array<std::vector<R>,5>&best=partial_buffers();int missing[5]={-1,-1,-1,-1,-1},areas[5]={INT_MAX,INT_MAX,INT_MAX,INT_MAX,INT_MAX};
 using Runner::Runner;
 template<class C>void capture(C&ctx,int g){
  auto&core=*ctx.core;if(core.un.size()!=1)return;int id=core.un[0],area=dims[2*id]*dims[2*id+1];
  if(area>=areas[g])return;areas[g]=area;missing[g]=id;best[g].resize(n);
  for(int j=0;j<n;j++){auto p=core.out[j];best[g][j]=ctx.axis?R{p.x,p.y,p.w,p.h}:R{p.y,p.x,p.h,p.w};}
 }
 int attempt_refit(int code,int*out){
  if(code>=2000&&code<2010){int g=(code-2000)%5,maxblock=code<2005?1:2;
   if(missing[g]<0)return 0;auto&layout=repair_buffer();layout=best[g];
   if(!repair(n,dims,layout,missing[g],L,W,maxblock))return 0;
   if(!valid(n,dims,layout,L,W))return -2;
   for(int i=0;i<n;i++){auto p=layout[i];out[4*i]=p.x;out[4*i+1]=p.y;out[4*i+2]=p.w;out[4*i+3]=p.h;}return 1;
  }
  int status=Runner::attempt(code,out);
  if(status==0&&code>=0&&code<250){int g=code/50;if(g<4){if(o[g])capture(*o[g],g);}else if(c)capture(*c,g);}
  return status;
 }
};
}
extern "C" __declspec(dllexport) int schedule_refit_pack(const int*codes,int count,int n,const int*dims,int L,int W,int*out,uint64_t*ns){
 auto start=std::chrono::steady_clock::now();int status=0;
 if(!codes||!dims||!out||!ns||n<1||n>256||count<1||count>300||L<=0||W<=0||L>4096||W>4096)return -1;
 int64_t area=0;for(int i=0;i<n;i++){int w=dims[2*i],h=dims[2*i+1];if(w<1||h<1||w>4096||h>4096)return -1;area+=int64_t(w)*h;}
 if(area>int64_t(L)*W){*ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();return 0;}
 try{refit::RR runner(n,dims,L,W);for(int j=0;j<count;j++){status=runner.attempt_refit(codes[j],out);if(status)break;}}catch(...){status=-3;}
 *ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();return status;
}

// Test-only differential hook for partial-layout repair; not used by the oracle.
extern "C" __declspec(dllexport) int repair_probe(int generic,int n,const int*d,int W,int H,int missing,int maxblock,int*out){
 if(n<1||n>256||missing<0||missing>=n||W<1||H<1||W>4096||H>4096)return -1;
 if(!generic&&(n>25||W>64||H>64))return -1;
 std::vector<refit::R>p(n);for(int i=0;i<n;i++)p[i]={out[4*i],out[4*i+1],out[4*i+2],out[4*i+3]};
 bool ok=generic?refit::repair_large(n,d,p,missing,W,H,maxblock):refit::repair_small(n,d,p,missing,W,H,maxblock);
 if(ok){if(!refit::valid(n,d,p,W,H))return -2;for(int i=0;i<n;i++){out[4*i]=p[i].x;out[4*i+1]=p[i].y;out[4*i+2]=p[i].w;out[4*i+3]=p[i].h;}}
 return ok?1:0;
}
