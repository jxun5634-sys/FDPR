// Exact traversal-preserving y-event sweep. All budgets remain unchanged.
// Obstruction intervals change only at q.y-h+1 or q.y+q.h (integer origins).
static std::vector<int> y_events(const std::vector<R>&fixed,int h,int H){
 std::vector<int>ys{0,H-h+1};ys.reserve(2*fixed.size()+2);
 for(auto q:fixed)if(q.w){int lo=std::max(0,q.y-h+1),hi=std::min(H-h+1,q.y+q.h);
  if(lo<hi){ys.push_back(lo);ys.push_back(hi);}}
 std::sort(ys.begin(),ys.end());ys.erase(std::unique(ys.begin(),ys.end()),ys.end());return ys;
}
static int positions_large(const std::vector<R>&fixed,int w0,int h0,int W,int H,R*out,int cap){
 int count=0;std::vector<std::pair<int,int>>intervals,gaps;intervals.reserve(fixed.size());gaps.reserve(fixed.size()+1);
 for(int rot=0;rot<2;rot++){
  int w=rot?h0:w0,h=rot?w0:h0;if(w>W||h>H||(rot&&w==h))continue;
  auto ys=y_events(fixed,h,H);
  for(size_t band=0;band+1<ys.size();band++){
   int y=ys[band];intervals.clear();gaps.clear();
   for(auto q:fixed)if(q.w&&y<q.y+q.h&&q.y<y+h){
    int lo=std::max(0,q.x-w+1),hi=std::min(W-w,q.x+q.w-1);
    if(lo<=hi)intervals.emplace_back(lo,hi);
   }
   std::sort(intervals.begin(),intervals.end());int x=0;
   for(auto [lo,hi]:intervals){if(x<lo)gaps.emplace_back(x,lo);x=std::max(x,hi+1);}
   if(x+w<=W)gaps.emplace_back(x,W-w+1);
   if(gaps.empty())continue; // Every integer row in this band has no free origin.
   for(;y<ys[band+1];y++)for(auto [lo,hi]:gaps)for(int xx=lo;xx<hi;xx++){
    out[count++]={xx,y,w,h};if(count==cap)return count;
   }
  }
 }return count;
}
static bool repair_large(int n,const int*d,std::vector<R>&out,int missing,int W,int H,int maxblock){
 if(n<1||n>256||W<1||H<1||W>4096||H>4096)return false;
 for(int i=0;i<n;i++)if(out[i].w){auto p=out[i];
  if(p.x<0||p.y<0||p.x+p.w>W||p.y+p.h>H)return false;
  for(int j=0;j<i;j++)if(out[j].w&&overlap(p,out[j]))return false;
 }
 R p0[256],p1[256];
 if(positions_large(out,d[2*missing],d[2*missing+1],W,H,p0,1)){out[missing]=p0[0];return true;}
 using Mask=std::array<uint64_t,4>;
 std::vector<Mask>seen;int repeats[32]={},trials=0;
 struct Event{int x,id;};std::vector<Event>events;events.reserve(2*n);
 for(int wanted=1;wanted<=maxblock;wanted++)for(int rot=0;rot<2;rot++){
  int w=d[2*missing+rot],h=d[2*missing+1-rot];if(w>W||h>H||(rot&&w==h))continue;
  auto ys=y_events(out,h,H);
  for(size_t band=0;band+1<ys.size();band++){
   int y0=ys[band];events.clear();
   for(int j=0;j<n;j++){auto q=out[j];if(!q.w||y0>=q.y+q.h||q.y>=y0+h)continue;
    int lo=std::max(0,q.x-w+1),hi=std::min(W-w,q.x+q.w-1);
    if(lo<=hi){events.push_back({lo,j});events.push_back({hi+1,j});}
   }
   std::sort(events.begin(),events.end(),[](Event a,Event b){return a.x<b.x;});
   // Each mask admits at most two origins across the WHOLE attempt. With
   // identical x masks in a band, two rows exhaust every eligible mask even
   // for width-one segments; later rows cannot change any attempt or budget.
   for(int y=y0;y<std::min(ys[band+1],y0+2);y++){
    Mask mask{};size_t e=0;int x=0;
    while(x+w<=W){
     while(e<events.size()&&events[e].x==x){int j=events[e++].id;mask[j/64]^=uint64_t(1)<<(j%64);}
     int next=e<events.size()?events[e].x:W-w+1;
     int nb=0;for(auto word:mask)nb+=std::popcount(word);
     if(nb==wanted){
      int si=0;while(si<(int)seen.size()&&seen[si]!=mask)si++;
      if(si==(int)seen.size()){if(si==32)return false;seen.push_back(mask);}
      for(int xx=x;xx<next&&repeats[si]<2;xx++){
       repeats[si]++;if(trials++>=32)return false;
       int blockers[2],bi=0;for(int j=0;j<n;j++)if(mask[j/64]&(uint64_t(1)<<(j%64)))blockers[bi++]=j;
       R p{xx,y,w,h};std::vector<R>fixed;fixed.reserve(n);
       for(int j=0;j<n;j++)if(out[j].w&&j!=blockers[0]&&(nb==1||j!=blockers[1]))fixed.push_back(out[j]);
       fixed.push_back(p);int a=blockers[0],b=nb==2?blockers[1]:-1;
       int na=positions_large(fixed,d[2*a],d[2*a+1],W,H,p0,nb==1?1:256);if(!na)continue;
       if(nb==1){out[missing]=p;out[a]=p0[0];return true;}
       int nbb=positions_large(fixed,d[2*b],d[2*b+1],W,H,p1,256);if(!nbb)continue;
       int checked=0;bool budget=false;
       for(int i=0;i<na&&!budget;i++)for(int j=0;j<nbb;j++){
        if(++checked>2048){budget=true;break;}
        if(!overlap(p0[i],p1[j])){out[missing]=p;out[a]=p0[i];out[b]=p1[j];return true;}
       }
      }
     }
     x=next;
    }
   }
  }
 }return false;
}
static bool repair(int n,const int*d,std::vector<R>&out,int missing,int W,int H,int maxblock){
 if(n<=25&&W<=64&&H<=64)return repair_small(n,d,out,missing,W,H,maxblock);
 return repair_large(n,d,out,missing,W,H,maxblock);
}
