// Generated reset-on-call scratch buffers.
// Generated allocation/pruning optimization; algorithms not changed.
// Independent fixed-bin adaptations; see README.md for departures from papers.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <numeric>
#include <tuple>
#include <vector>
using namespace std;
struct R {int x,y,w,h;}; // internal x = container width, y = container length
struct Item {int w,h,id;};
using Layout=vector<R>;
static bool overlap(R a,R b){return a.x<b.x+b.w&&b.x<a.x+a.w&&a.y<b.y+b.h&&b.y<a.y+a.h;}
static bool inside(R a,R b){return a.x>=b.x&&a.y>=b.y&&a.x+a.w<=b.x+b.w&&a.y+a.h<=b.y+b.h;}
static long long area(R a){return 1LL*a.w*a.h;}
static const vector<Item>& sorted_items(const vector<Item>& in,int order,bool normalize=false){
 thread_local vector<Item>a;a=in;if(normalize)for(auto&t:a)if(t.w<t.h)swap(t.w,t.h);
 auto before=[order](Item p,Item q){
  auto key=[order](Item t){int lo=min(t.w,t.h),hi=max(t.w,t.h);long long ar=1LL*lo*hi;
   if(order==0)return make_tuple(ar,(long long)hi,lo);
   if(order==1)return make_tuple((long long)hi,(long long)lo,lo);
   if(order==2)return make_tuple((long long)lo,(long long)hi,lo);
   return make_tuple((long long)hi+lo,ar,hi);};
  return key(p)>key(q);
 };
 // Stable insertion sort: equality does not move an earlier item. Avoid the
 // temporary allocation of stable_sort for the validated small-item domain.
 if(a.size()<=25){for(size_t i=1;i<a.size();i++){Item p=a[i];size_t j=i;
  while(j&&before(p,a[j-1])){a[j]=a[j-1];--j;}a[j]=p;}}
 else stable_sort(a.begin(),a.end(),before);
 return a;
}
struct Seg {int x,w,h;};
static void merge_seg(vector<Seg>&s){
 int next=0;for(int j=0;j<(int)s.size();j++){auto t=s[j];if(t.w<=0)continue;
  if(next&&s[next-1].h==t.h)s[next-1].w+=t.w;else s[next++]=t;
 }s.resize(next);
}
static void put_seg(vector<Seg>&s,int idx,int x,int w,int h){
 Seg old=s[idx];s[idx]={x,w,h};
 if(x>old.x){s.insert(s.begin()+idx,{old.x,x-old.x,old.h});idx++;}
 if(x+w<old.x+old.w)s.insert(s.begin()+idx+1,{x+w,old.x+old.w-x-w,old.h});
 merge_seg(s);
}
static int low_seg(const vector<Seg>&s){int k=0;for(int i=1;i<(int)s.size();i++)if(s[i].h<s[k].h)k=i;return k;}
static bool raise_gap(vector<Seg>&s,int k,int H){
 int h=min(k?s[k-1].h:H,k+1<(int)s.size()?s[k+1].h:H);
 if(h<=s[k].h)return false;s[k].h=h;merge_seg(s);return true;
}
// Zhao-style matched-edge fitness, linear scan, three deterministic orders.
// Missing exterior neighbour is treated as the finite opposite height (type 1).
static bool edge_fit(const vector<Item>& in,int W,int H,int order,Layout& out){
 const auto&a=sorted_items(in,order);thread_local vector<char>used;used.assign(a.size(),0);thread_local vector<Seg>s;s.clear();s.reserve(in.size()+2);s.push_back({0,W,0});out.clear();
 long long slack=1LL*W*H,lost=0;for(auto t:in)slack-=1LL*t.w*t.h;
 int attempts=0;
 while(out.size()<a.size()&&++attempts<10000){
  int k=low_seg(s);Seg g=s[k];int lh=k?s[k-1].h-g.h:-1,rh=k+1<(int)s.size()?s[k+1].h-g.h:-1;
  int best=-1,bi=-1,bw=0,bh=0,bx=0;
  for(int i=0;i<(int)a.size();i++)if(!used[i])for(int rot=0;rot<2;rot++){
   int w=rot?min(a[i].w,a[i].h):max(a[i].w,a[i].h),h=rot?max(a[i].w,a[i].h):min(a[i].w,a[i].h);
   if(w>g.w||g.h+h>H)continue;
   int l=lh,r=rh;if(l<0)l=r;if(r<0)r=l;
   int score=0;int side=0;
   if(l<0&&r<0)score=(w==g.w);
   else if(l==r)score=(w==g.w&&h==l)?3:((w==g.w||h==l)?1:0);
   else {score=(w==g.w)+(h==l||h==r);if(w<g.w&&h==r&&h!=l)side=1;}
   if(score>best){best=score;bi=i;bw=w;bh=h;bx=side?g.x+g.w-w:g.x;}
  }
  if(bi<0){int nh=min(k?s[k-1].h:H,k+1<(int)s.size()?s[k+1].h:H);
   lost+=1LL*s[k].w*(nh-s[k].h);if(lost>slack)return false;
   if(!raise_gap(s,k,H))return false;continue;}
  used[bi]=1;out.push_back({bx,g.h,bw,bh});put_seg(s,k,bx,bw,g.h+bh);
 }return out.size()==a.size();
}
// BBF-style horizontal and leftmost vertical niches. Four fixed configurations,
// not the paper's exhaustive policy portfolio. Vertical exact = fill vertical span.
struct BidirResume {
 bool saved=false;int attempts=0;long long lost=0;
 vector<char>used;vector<Seg>segments;Layout output;
 void reset(){saved=false;attempts=0;lost=0;used.clear();segments.clear();output.clear();}
};
static bool bidirectional(const vector<Item>& in,int W,int H,int mode,Layout& out,BidirResume* resume=nullptr){
 const auto&a=sorted_items(in,1,true);thread_local vector<char>used;used.assign(a.size(),0);thread_local vector<Seg>s;s.clear();s.reserve(in.size()+2);s.push_back({0,W,0});out.clear();
 long long slack=1LL*W*H,lost=0;for(auto t:in)slack-=1LL*t.w*t.h;
 long long ar=0;int forced=0;for(auto t:a){ar+=1LL*t.w*t.h;if(max(t.w,t.h)>W)forced=max(forced,max(t.w,t.h));}
 int target=(mode<2)?max(forced,(int)((ar+W-1)/W)):H;
 target=min(target,H);bool vertical_first=(mode%2==0);int attempts=0;
 if(resume){
  if(vertical_first)resume->reset();
  else {
   if(!resume->saved)return false;
   used=resume->used;s=resume->segments;out=resume->output;lost=resume->lost;attempts=resume->attempts;
  }
 }

 while(out.size()<a.size()&&++attempts<10000){
  int low=low_seg(s),vk=-1;for(int j=0;j<(int)s.size();j++)if(s[j].h<target){vk=j;break;}
  int bi=-1,bk=-1,bw=0,bh=0;
  auto search=[&](bool vertical,bool exact){
   int k=vertical?vk:low;if(k<0)return false;auto g=s[k];
   tuple<int,int,int,int> best{-1000000000,0,0,0};
   for(int i=0;i<(int)a.size();i++)if(!used[i])for(int rot=0;rot<2;rot++){
    int w=rot?a[i].h:a[i].w,h=rot?a[i].w:a[i].h;
    if(w>g.w||g.h+h>(vertical?target:H))continue;
    if(exact&&(vertical?h!=target-g.h:w!=g.w))continue;
    // Horizontal: exact TRE, non-exact FP. Vertical: closest cross-span,
    // then greatest longitudinal extent (WR in the rotated niche frame).
    auto key=vertical?make_tuple(exact?w:h,exact?h:w,-i,-rot):make_tuple(-i,-rot,0,0);
    if(key>best){best=key;bi=i;bk=k;bw=w;bh=h;}
    if(!vertical||(exact&&w==g.w))return true;
   }return bi>=0;
  };
  bool hit;
  if(resume&&vertical_first&&!resume->saved){
   // With no vertical-exact candidate, the original two search orders agree.
   hit=search(true,true);
   if(hit){
    int vi=bi,vk0=bk,vw=bw,vh=bh;
    bi=-1;bk=-1;bw=bh=0;bool horizontal=search(false,true);
    if(horizontal&&(bi!=vi||bk!=vk0||bw!=vw||bh!=vh)){
     resume->saved=true;resume->attempts=attempts-1;resume->lost=lost;
     resume->used=used;resume->segments=s;resume->output=out;
    }
    bi=vi;bk=vk0;bw=vw;bh=vh;
   }else hit=search(false,true)||search(false,false)||search(true,false);
  }else hit=search(vertical_first,true)||search(!vertical_first,true)||search(false,false)||search(true,false);
  if(!hit){int nh=min(low?s[low-1].h:H,low+1<(int)s.size()?s[low+1].h:H);
   lost+=1LL*s[low].w*(nh-s[low].h);if(lost>slack)return false;
   if(!raise_gap(s,low,H))return false;continue;}
  auto g=s[bk];int x=g.x;
  if(bk==low){int left=bk?s[bk-1].h:H+1,right=bk+1<(int)s.size()?s[bk+1].h:H+1;
   if(right>left)x=g.x+g.w-bw; // TN, deterministic left on ties
  }
  used[bi]=1;out.push_back({x,g.h,bw,bh});put_seg(s,bk,x,bw,g.h+bh);
 }return out.size()==a.size();
}
static void split_free(R f,R p,vector<R>&next){
 if(!overlap(f,p)){next.push_back(f);return;}
 if(p.x>f.x)next.push_back({f.x,f.y,p.x-f.x,f.h});
 if(p.x+p.w<f.x+f.w)next.push_back({p.x+p.w,f.y,f.x+f.w-p.x-p.w,f.h});
 if(p.y>f.y)next.push_back({f.x,f.y,f.w,p.y-f.y});
 if(p.y+p.h<f.y+f.h)next.push_back({f.x,p.y+p.h,f.w,f.y+f.h-p.y-p.h});
}
static void prune_free(vector<R>&v){
 vector<R> t;t.reserve(v.size());
 for(int i=0;i<(int)v.size();i++){
  bool drop=false;for(int j=0;j<(int)v.size();j++)if(i!=j&&inside(v[i],v[j])&&(!inside(v[j],v[i])||j<i)){drop=true;break;}
  if(!drop)t.push_back(v[i]);
 }v.swap(t);
 stable_sort(v.begin(),v.end(),[](R a,R b){return area(a)>area(b);});
}
// Residual-space maximization: two-level affected-largest-RS / area-vector
// comparison; eight corner/orientation configurations. No local search.
static bool residual(const vector<Item>&in,int W,int H,int order,Layout&out){
 const auto&a=sorted_items(in,order);vector<R>free{{0,0,W,H}},next,bestnext;
 vector<long long>score,bestscore;out.clear();
 for(auto item:a){
  bool have=false;long long bestaffected=0;R chosen{};
  for(int f=(int)free.size()-1;f>=0;f--){
   auto box=free[f];if(have&&area(box)>bestaffected)break;
   for(int rot=0;rot<2;rot++){
    int w=rot?min(item.w,item.h):max(item.w,item.h),h=rot?max(item.w,item.h):min(item.w,item.h);
    if(w>box.w||h>box.h||(rot&&w==h))continue;
    for(int corner=0;corner<4;corner++){
     if((corner&1)&&w==box.w)continue;if((corner&2)&&h==box.h)continue;
     R p{(corner&1)?box.x+box.w-w:box.x,(corner&2)?box.y+box.h-h:box.y,w,h};
     long long affected=0;for(auto rs:free)if(overlap(rs,p)){affected=area(rs);break;}
     if(have&&affected>bestaffected)continue;
     next.clear();for(auto rs:free)split_free(rs,p,next);
     score.clear();for(auto rs:next)score.push_back(area(rs));sort(score.rbegin(),score.rend());
     if(!have||affected<bestaffected||(affected==bestaffected&&score>bestscore)){
      have=true;bestaffected=affected;bestscore=score;bestnext=next;chosen=p;
     }
    }
   }
  }
  if(!have)return false;out.push_back(chosen);free=bestnext;prune_free(free);
 }return true;
}
// Projected-corner extreme-point family adaptation. Three fixed orders.
// Every rectangle adds right/bottom projected corner points; no backtracking.
static bool extreme(const vector<Item>&in,int W,int H,int order,Layout&out){
 const auto&a=sorted_items(in,order);vector<pair<int,int>>points{{0,0}};out.clear();
 for(auto item:a){
  bool have=false;R chosen{};tuple<int,int,int,int>best{0,0,0,0};
  for(auto [x,y]:points)for(int rot=0;rot<2;rot++){
   int w=rot?max(item.w,item.h):min(item.w,item.h),h=rot?min(item.w,item.h):max(item.w,item.h);
   R p{x,y,w,h};if(x+w>W||y+h>H)continue;bool bad=false;
   for(auto r:out)if(overlap(p,r)){bad=true;break;}if(bad)continue;
   // Minimum top height, then bottom-left, then narrower orientation.
   auto score=make_tuple(y+h,y,x,w);if(!have||score<best){have=true;chosen=p;best=score;}
  }
  if(!have)return false;out.push_back(chosen);
  // Re-project corners of all placed boxes: later boxes can change supports.
  points.clear();points.emplace_back(0,0);
  for(auto r:out){
   int px=r.x+r.w,py=r.y+r.h,down=0,left=0;
   for(auto q:out){
    if(q.x<=px&&px<q.x+q.w&&q.y+q.h<=r.y)down=max(down,q.y+q.h);
    if(q.y<=py&&py<q.y+q.h&&q.x+q.w<=r.x)left=max(left,q.x+q.w);
   }
   points.emplace_back(px,r.y);points.emplace_back(r.x,py);
   points.emplace_back(px,down);points.emplace_back(left,py);
  }
  sort(points.begin(),points.end());points.erase(unique(points.begin(),points.end()),points.end());
  points.erase(remove_if(points.begin(),points.end(),[&](auto p){
   if(p.first>=W||p.second>=H)return true;
   for(auto r:out)if(p.first>=r.x&&p.first<r.x+r.w&&p.second>=r.y&&p.second<r.y+r.h)return true;
   return false;
  }),points.end());
 }return true;
}
static bool valid(const vector<Item>&items,const Layout&out,int W,int H){
 if(items.size()!=out.size())return false;thread_local vector<pair<int,int>>a,b;a.clear();b.clear();a.reserve(items.size());b.reserve(items.size());
 for(auto p:items)a.emplace_back(min(p.w,p.h),max(p.w,p.h));
 for(int i=0;i<(int)out.size();i++){auto p=out[i];if(p.x<0||p.y<0||p.w<=0||p.h<=0||p.x+p.w>W||p.y+p.h>H)return false;
  b.emplace_back(min(p.w,p.h),max(p.w,p.h));for(int j=0;j<i;j++)if(overlap(p,out[j]))return false;
 }sort(a.begin(),a.end());sort(b.begin(),b.end());return a==b;
}
extern "C" __declspec(dllexport) int fast_pack(int method,int n,const int*dims,int L,int W,int*coords,uint64_t*nanos){
 auto start=chrono::steady_clock::now();int status=0;
 try{
  if(method<0||method>3||n<=0||n>256||L<=0||W<=0)return -1;
  thread_local vector<Item>items;items.clear();items.reserve(n);for(int i=0;i<n;i++){if(dims[2*i]<=0||dims[2*i+1]<=0)return -1;items.push_back({dims[2*i],dims[2*i+1],i});}
  thread_local Layout out;out.clear();out.reserve(n);
  if(method==0){for(int order:{3,0,1})if(edge_fit(items,W,L,order,out)){status=1;break;}}
  if(method==1){
   thread_local BidirResume resume;resume.reset();
   long long ar=0;int forced=0;for(auto t:items){ar+=1LL*t.w*t.h;if(max(t.w,t.h)>W)forced=max(forced,max(t.w,t.h));}
   bool identicalTargets=max((long long)forced,(ar+W-1)/W)>=L;
   for(int mode=0;mode<(identicalTargets?2:4);mode++)if(bidirectional(items,W,L,mode,out,&resume)){status=1;break;}
  }
  if(method==2){for(int order:{2,1,0})if(residual(items,W,L,order,out)){status=1;break;}}
  if(method==3){for(int order:{0,1,2})if(extreme(items,W,L,order,out)){status=1;break;}}
  if(status){if(!valid(items,out,W,L))status=-1;else for(int i=0;i<n;i++){
   coords[4*i]=out[i].y;coords[4*i+1]=out[i].x;coords[4*i+2]=out[i].h;coords[4*i+3]=out[i].w;
  }}
 }catch(...){status=-1;}
 *nanos=chrono::duration_cast<chrono::nanoseconds>(chrono::steady_clock::now()-start).count();return status;
}
