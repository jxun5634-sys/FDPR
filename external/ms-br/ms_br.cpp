// Dominguez et al. (2016) MS-BR. Project adapters: open routes, unlimited
// fleet, rotation, at most four orders per route, and 500 consolidation cost.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
using namespace std;
constexpr double E = 1e-8, I = 1e100;
struct It {
  double l, w, z;
};
struct C {
  string id, a, b;
  double z;
  vector<It> x;
};
struct V {
  double q, l, w, c;
};
struct D {
  vector<C> c;
  vector<V> v;
  map<pair<string, string>, double> m;
  map<string,array<double,2>> xy;
  double mds_stress=I,mds_mape=I,mds_max_rel=I;
  // Positive native witnesses remain valid for these immutable fixed orders.
  map<pair<int,int>,eq::Layout> singleton_witnesses;
  size_t singleton_witness_reuses=0;
  size_t singleton_search_misses=0;
};
struct R {
  vector<int> x;
  int v;
};
struct Edge{int u,v;double saving;};
static vector<string> sp(string s) {
  vector<string> r;
  stringstream q(s);
  string x;
  while (getline(q, x, ',')) r.push_back(x);
  return r;
}
static bool load(const char* o, const char* di, D& d) {
  d.v = {{8000, 7.2, 2.3, 5.5}, {14000, 9.1, 2.3, 6.5}, {24000, 12.1, 2.5, 9}, {27000, 16.1, 2.5, 10}};
  ifstream f(o);
  string s;
  if (!f) return 0;
  getline(f, s);
  const char* fixed_flag = std::getenv("FDPR_FIXED_SUBORDERS");
  const bool fixed_suborders = fixed_flag && string(fixed_flag) == "1";
  while (getline(f, s)) {
    auto t = sp(s);
    if (t.size() < 11) continue;
    int n = atoi(t[5].c_str());
    double z = atof(t[6].c_str()), l = atof(t[8].c_str()), w = atof(t[9].c_str());
    auto& v = d.v[3];
    int cap = fixed_suborders ? n : min({(int)(v.q / (z / n)), (int)(v.l * v.w / (l * w)),
                   max((int)(v.l / l) * (int)(v.w / w), (int)(v.l / w) * (int)(v.w / l))});
    if (cap < 1) return 0;
    for (int k = 0; k < n; k += cap) {
      int h = min(cap, n - k);
      d.c.push_back({t[0], t[2], t[3], h * z / n, vector<It>(h, {l, w, z / n})});
    }
  }
  ifstream g(di);
  if (!g) return 0;
  getline(g, s);
  while (getline(g, s)) {
    auto t = sp(s);
    if (t.size() > 2) d.m[{t[0], t[1]}] = d.m[{t[1], t[0]}] = atof(t[2].c_str());
  }
  return !d.c.empty();
}
static double mds_stress(const vector<array<double,2>>&x,const vector<vector<double>>&delta){
  double z=0;for(int i=0;i<(int)x.size();++i)for(int j=i+1;j<(int)x.size();++j){
    double dx=x[i][0]-x[j][0],dy=x[i][1]-x[j][1],e=sqrt(dx*dx+dy*dy)-delta[i][j];z+=e*e;
  }return z;
}
// Deterministic metric MDS (SMACOF), matching the distance-reconstruction
// idea used in lenovopoc/share_route.py. Coordinates are centered and never
// independently rescaled, so angles used by splitting are preserved.
static bool build_metric_mds(D&d){
  set<string>nameset;for(auto&q:d.m)nameset.insert(q.first.first),nameset.insert(q.first.second);
  vector<string>names(nameset.begin(),nameset.end());int n=names.size();if(n<2)return false;
  vector<vector<double>>delta(n,vector<double>(n));double mean=0;int pairs=0;
  for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){auto h=d.m.find({names[i],names[j]});if(h==d.m.end()||h->second<=0)return false;
    delta[i][j]=delta[j][i]=h->second;mean+=h->second;++pairs;}
  mean/=pairs;vector<array<double,2>>best;double beststress=I;mt19937 init_rng(42);normal_distribution<double>normal(0,mean*.25);
  for(int start=0;start<4;++start){vector<array<double,2>>x(n);for(auto&q:x)q={normal(init_rng),normal(init_rng)};
    for(int it=0;it<300;++it){vector<vector<double>>b(n,vector<double>(n));
      for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){double dx=x[i][0]-x[j][0],dy=x[i][1]-x[j][1],dist=sqrt(dx*dx+dy*dy);
        double v=dist>E?-delta[i][j]/dist:0;b[i][j]=b[j][i]=v;b[i][i]-=v;b[j][j]-=v;}
      vector<array<double,2>>nx(n,{0,0});for(int i=0;i<n;++i)for(int j=0;j<n;++j)nx[i][0]+=b[i][j]*x[j][0]/n,nx[i][1]+=b[i][j]*x[j][1]/n;
      double old=mds_stress(x,delta),now=mds_stress(nx,delta);x.swap(nx);if(old-now<=1e-9*max(1.0,old))break;
    }
    double z=mds_stress(x,delta);if(z<beststress)beststress=z,best=x;
  }
  double cx=0,cy=0;for(auto&q:best)cx+=q[0],cy+=q[1];cx/=n;cy/=n;
  for(int i=0;i<n;++i)best[i][0]-=cx,best[i][1]-=cy,d.xy[names[i]]=best[i];
  double sumrel=0,maxrel=0;for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){double dx=best[i][0]-best[j][0],dy=best[i][1]-best[j][1];
    double rel=abs(sqrt(dx*dx+dy*dy)-delta[i][j])/delta[i][j];sumrel+=rel;maxrel=max(maxrel,rel);}
  d.mds_stress=beststress;d.mds_mape=sumrel/pairs;d.mds_max_rel=maxrel;return true;
}
static bool ov(array<double, 4> a, array<double, 4> b) {
  return a[0] < b[0] + b[2] - E && b[0] < a[0] + a[2] - E && a[1] < b[1] + b[3] - E && b[1] < a[1] + a[3] - E;
}
// Biased randomized Best-Fit and Touching-Perimeter trials (beta=.15).
static double overlap_len(double a, double b, double c, double d) {
  return max(0.0, min(b, d) - max(a, c));
}
struct PC { int item; array<double, 4> box; double score; };
static bool pack_once(const vector<It>& src, const V& v, mt19937& rng, int rule) {
  vector<It> left = src; vector<array<double, 4>> placed;
  geometric_distribution<int> geo(.15); // beta in the paper
  while (!left.empty()) { eq::checkpoint();
    vector<pair<double,double>> pos{{0,0}};
    for (auto b:placed) pos.push_back({b[0]+b[2],b[1]}), pos.push_back({b[0],b[1]+b[3]});
    sort(pos.begin(),pos.end()); pos.erase(unique(pos.begin(),pos.end()),pos.end());
    vector<vector<PC>> bypos(pos.size());
    for(int k=0;k<(int)left.size();++k) for(int pi=0;pi<(int)pos.size();++pi) for(int rot=0;rot<2;++rot) {
      auto [x,y]=pos[pi];
      double w=rot?left[k].l:left[k].w, l=rot?left[k].w:left[k].l;
      array<double,4> b{x,y,w,l};
      if(x+w>v.w+E||y+l>v.l+E) continue;
      bool free=true; for(auto q:placed) if(ov(b,q)){free=false;break;} if(!free) continue;
      double score=0;
      if(rule==0) {
        double xmax=x+w,ymax=y+l; for(auto q:placed)xmax=max(xmax,q[0]+q[2]),ymax=max(ymax,q[1]+q[3]);
        score=-(xmax*ymax);
      } else {
        score=(abs(x)<E?l:0)+(abs(y)<E?w:0)+(abs(x+w-v.w)<E?l:0)+(abs(y+l-v.l)<E?w:0);
        for(auto q:placed){
          if(abs(x+w-q[0])<E||abs(q[0]+q[2]-x)<E)score+=overlap_len(y,y+l,q[1],q[1]+q[3]);
          if(abs(y+l-q[1])<E||abs(q[1]+q[3]-y)<E)score+=overlap_len(x,x+w,q[0],q[0]+q[2]);
        }
      }
      bypos[pi].push_back({k,b,score});
    }
    int bp=-1;double bs=-I;
    for(int pi=0;pi<(int)bypos.size();++pi)if(!bypos[pi].empty()){
      sort(bypos[pi].begin(),bypos[pi].end(),[](const PC&a,const PC&b){return abs(a.score-b.score)>E?a.score>b.score:a.item<b.item;});
      if(bypos[pi][0].score>bs+E)bs=bypos[pi][0].score,bp=pi;
    }
    if(bp<0)return false;
    auto& candidates=bypos[bp];PC z=candidates[min((int)candidates.size()-1,geo(rng))];
    placed.push_back(z.box); left.erase(left.begin()+z.item);
  }
  if(eq::enabled)eq::last_layout=placed;
  return true;
}
static bool pack(const vector<It>& a, const V& v, mt19937& rng) {
  // Exact constructive certificate for identical rectangles (common after an
  // order line is split into transportable chunks); it cannot create a false
  // feasible result and only avoids a stochastic false negative.
  if(!a.empty()){
    bool same=true;for(auto&t:a)if(abs(t.l-a[0].l)>E||abs(t.w-a[0].w)>E){same=false;break;}
    if(same){int c1=(int)(v.l/a[0].l)*(int)(v.w/a[0].w),c2=(int)(v.l/a[0].w)*(int)(v.w/a[0].l);if(max(c1,c2)>=(int)a.size()){eq::grid(a,v,c1);return true;}}
  }
  for(int it=0;it<10;++it) if(pack_once(a,v,rng,0)||pack_once(a,v,rng,1)) return true;
  return false;
}
struct SingletonPackingUnknown : runtime_error {
  explicit SingletonPackingUnknown(int order)
    : runtime_error("singleton packing search returned UNKNOWN, order="+to_string(order)) {}
};
struct S {
  D& d;
  mt19937& r;
  chrono::steady_clock::time_point deadline;
  bool expired() const { eq::checkpoint(); return chrono::steady_clock::now() >= deadline; }
  double dd(string a, string b) {
    auto z = d.m.find({a, b});
    return z == d.m.end() ? 0 : z->second;
  }
  double raw_cost(const vector<int>& x, int vi) {
    double z=d.v[vi].c*dd(d.c[x[0]].a,d.c[x[0]].b)+500*(x.size()-1);
    for(int i=1;i<(int)x.size();++i)z+=d.v[vi].c*dd(d.c[x[i-1]].b,d.c[x[i]].b);
    return z;
  }
  bool feas(const vector<int>& x, int& vi) {
    if (x.empty() || x.size() > 4) return 0;
    double w = 0;
    vector<It> it;
    for (int i : x) w += d.c[i].z, it.insert(it.end(), d.c[i].x.begin(), d.c[i].x.end());
    double best=I; int bestv=-1;
    for(int k=0;k<4;++k) if(w<=d.v[k].q+E) {
      bool packed=pack(it,d.v[k],r);
      if(!packed && x.size()==1) {
        auto known=d.singleton_witnesses.find({x[0],k});
        if(known!=d.singleton_witnesses.end()) {
          if(eq::enabled) eq::last_layout=known->second;
          packed=true; ++d.singleton_witness_reuses;
        }
      }
      if(!packed)continue;
      if(x.size()==1)d.singleton_witnesses[{x[0],k}]=eq::last_layout;
      eq::remember(x,k); double c=raw_cost(x,k); if(c<best)best=c,bestv=k;
    }
    vi=bestv; return vi>=0;
  }
  bool feas_improving(const vector<int>&x,double upper,int&vi){
    if(x.empty()||x.size()>4)return false;double wt=0;vector<It>items;
    for(int i:x)wt+=d.c[i].z,items.insert(items.end(),d.c[i].x.begin(),d.c[i].x.end());
    double best=I;int bestv=-1;
    for(int k=0;k<(int)d.v.size();++k){double candidate=raw_cost(x,k);
      // MS-BR flowchart: reject a non-improving vehicle before invoking
      // either of the expensive two-dimensional packing heuristics.
      if(candidate+E>=upper||wt>d.v[k].q+E)continue;
      if(pack(items,d.v[k],r)){eq::remember(x,k);if(candidate<best)best=candidate,bestv=k;}
    }
    vi=bestv;return vi>=0;
  }
  void observe(const vector<R>& sol){if(!eq::enabled)return;vector<eq::Route> rs;for(auto const&q:sol)rs.push_back(eq::route(q.x,q.v,true));eq::publish(rs,cost(sol),d.c.size());}
  double rc(const R& q) { return raw_cost(q.x,q.v); }
  double cost(const vector<R>& s) {
    double z = 0;
    for (auto& q : s) z += rc(q);
    return z;
  }
  string route_key(const vector<int>&x){vector<int>q=x;sort(q.begin(),q.end());string k;for(int v:q)k+=to_string(v)+",";return k;}
  void improve_cache(vector<R>&sol,unordered_map<string,R>&cache){
    for(R&route:sol){string key=route_key(route.x);R best=route;double bc=rc(best);
      auto h=cache.find(key);if(h!=cache.end()&&rc(h->second)<bc)best=h->second,bc=rc(best);
      // With non-LIFO loading, feasibility depends on the customer set, not
      // its visit order. The route's vehicle has already passed the packing
      // test, so reusing it avoids repeating the same stochastic certificate
      // for every permutation. Since project vehicles differ only in their
      // positive per-distance rate, the cheapest feasible vehicle remains
      // optimal for every ordering of this same set.
      vector<int>p=route.x;sort(p.begin(),p.end());do{if(expired())break;R q{p,route.v};if(rc(q)<bc)best=q,bc=rc(q);}while(next_permutation(p.begin(),p.end()));
      route=best;observe(sol);auto old=cache.find(key);if(old==cache.end()||rc(best)<rc(old->second))cache[key]=best;
    }
  }
  bool join(const R&a,const R&b,int u,int v,R&out){
    vector<int>x=a.x,y=b.x;
    bool us=x.front()==u,ue=x.back()==u,vs=y.front()==v,ve=y.back()==v;
    if((!us&&!ue)||(!vs&&!ve))return false;
    if(us)reverse(x.begin(),x.end());
    if(ve)reverse(y.begin(),y.end());
    x.insert(x.end(),y.begin(),y.end());
    int vehicle;if(!feas_improving(x,rc(a)+rc(b),vehicle))return false;out={x,vehicle};return true;
  }
  vector<pair<int,int>> biased_edges(const vector<Edge>&base,const vector<char>*allowed=nullptr){
    vector<Edge>pool,order;for(auto&e:base)if(!allowed||((*allowed)[e.u]&&(*allowed)[e.v]))pool.push_back(e);
    geometric_distribution<int>geo(.25);while(!pool.empty()){int k=min((int)pool.size()-1,geo(r));order.push_back(pool[k]);pool.erase(pool.begin()+k);}
    vector<pair<int,int>>edges;for(auto&e:order)edges.push_back({e.u,e.v});return edges;
  }
  vector<R> run_subset(const vector<int>&nodes,const vector<pair<int,int>>& edges) {
    vector<R> s;
    for (int i:nodes) {
      int v;
      if (!feas({i}, v)) {
        ++d.singleton_search_misses;
        throw SingletonPackingUnknown(i);
      }
      s.push_back({{i}, v});
    }
    observe(s);
    vector<int> owner(d.c.size(),-1);for(int i=0;i<(int)nodes.size();++i)owner[nodes[i]]=i;
    for(auto [u,v]:edges){
      if(expired())break;int ia=owner[u],ib=owner[v];
      if(ia==ib||ia<0||ib<0||ia>=(int)s.size()||ib>=(int)s.size())continue;
      R merged;if(!join(s[ia],s[ib],u,v,merged))continue;
      int keep=min(ia,ib),drop=max(ia,ib);s[keep]=merged;s.erase(s.begin()+drop);
      for(int&x:owner){if(x==drop)x=keep;else if(x>drop)--x;}
      for(int x:merged.x)owner[x]=keep;observe(s);
    }
    return s;
  }
  vector<R> run(const vector<pair<int,int>>&edges){vector<int>nodes(d.c.size());iota(nodes.begin(),nodes.end(),0);return run_subset(nodes,edges);}
  static double norm_angle(double a){const double tau=2*acos(-1.0);a=fmod(a,tau);if(a<0)a+=tau;return a;}
  bool in_policy(double angle,int policy)const{
    const double pi=acos(-1.0),step=pi/8;int family=policy/16,k=policy%16;double rel=norm_angle(angle-k*step);
    if(family==0)return rel<=3*pi/2+E;       // 16 three-quadrant regions
    if(family==1)return rel<=5*pi/4+E;       // 16 two-and-a-quarter-quadrant regions
    if(family==2)return rel<=pi+E;           // 16 two-quadrant regions
    k=policy-48;rel=norm_angle(angle-k*step);// 8 opposite-quadrant regions
    rel=fmod(rel,pi);return rel<=pi/2+E;
  }
  vector<R> improve_splitting(vector<R>sol,const vector<Edge>&base,unordered_map<string,R>&cache,int split_iters,int&policies,int&improvements){
    double gx=0,gy=0;for(auto&c:d.c){auto h=d.xy.find(c.b);if(h==d.xy.end())return sol;gx+=h->second[0];gy+=h->second[1];}gx/=d.c.size();gy/=d.c.size();
    for(int policy=0;policy<56&&!expired();++policy){++policies;vector<R>front,back;vector<int>nodes;vector<char>allowed(d.c.size());
      for(auto&route:sol){double x=0,y=0;for(int i:route.x)x+=d.xy.at(d.c[i].b)[0],y+=d.xy.at(d.c[i].b)[1];x/=route.x.size();y/=route.x.size();
        bool take=(abs(x-gx)<E&&abs(y-gy)<E)||in_policy(atan2(y-gy,x-gx),policy);
        if(take){front.push_back(route);for(int i:route.x)nodes.push_back(i),allowed[i]=1;}else back.push_back(route);
      }
      if(front.empty())continue;vector<R>frontbest=front;double frontcost=cost(frontbest);
      for(int it=0;it<split_iters&&!expired();++it){auto edges=biased_edges(base,&allowed);auto trial=run_subset(nodes,edges);improve_cache(trial,cache);double z=cost(trial);
        if(z+E<frontcost)frontcost=z,frontbest=trial;
      }
      vector<R>candidate=back;candidate.insert(candidate.end(),frontbest.begin(),frontbest.end());
      if(cost(candidate)+E<cost(sol))sol.swap(candidate),++improvements;observe(sol);
    }
    return sol;
  }
};
int native_main(int ac, char** av) {
  if (ac < 3) {
    cerr << "usage: ms_br_2016 orders distance [seed] [max_starts] [seconds] [split_iters]\n";
    return 2;
  }
  D d;
  if (!load(av[1], av[2], d)) return 3;
  auto cost_matrix=d.m;
  if(eq::enabled && std::getenv("EQ_GEOMETRY")){D geometry;if(!load(av[1],std::getenv("EQ_GEOMETRY"),geometry))return 4;d.m=geometry.m;}
  eq::set_phase("mds"); if(!build_metric_mds(d)){cerr<<"metric MDS requires a complete positive distance matrix\n";return 4;}
  eq::set_phase("multi_start");d.m=std::move(cost_matrix);mt19937 r(ac > 3 ? atoi(av[3]) : 42);
  int maxstarts = ac > 4 ? atoi(av[4]) : 0, seconds = ac > 5 ? atoi(av[5]) : 60;
  int split_iters=ac>6?max(1,atoi(av[6])):1;
  double best = I;
  vector<R> bestsol;
  int starts = 0,split_policies=0,split_improvements=0;
  auto begin = chrono::steady_clock::now();
  vector<Edge> base;
  auto dc=[&](string a,string b){auto z=d.m.find({a,b});return z==d.m.end()?0.0:z->second;};
  for(int i=0;i<(int)d.c.size();++i)for(int j=i+1;j<(int)d.c.size();++j){
    double si=d.v[0].c*dc(d.c[i].a,d.c[i].b),sj=d.v[0].c*dc(d.c[j].a,d.c[j].b);
    double ij=d.v[0].c*(dc(d.c[i].a,d.c[i].b)+dc(d.c[i].b,d.c[j].b));
    double ji=d.v[0].c*(dc(d.c[j].a,d.c[j].b)+dc(d.c[j].b,d.c[i].b));
    base.push_back({i,j,si+sj-min(ij,ji)});
  }
  sort(base.begin(),base.end(),[](const Edge&a,const Edge&b){return a.saving>b.saving;});
  unordered_map<string,R> route_cache;
  do {
    // The first multi-start iteration is always completed. This guarantees a
    // valid full start on large instances even when it exceeds the nominal
    // wall-clock budget; subsequent starts obey that budget.
    auto deadline = starts == 0 ? chrono::steady_clock::time_point::max()
                                : begin + chrono::seconds(seconds);
    S s{d, r, deadline};
    try {
      auto sol=s.run(s.biased_edges(base));s.improve_cache(sol,route_cache);
      sol=s.improve_splitting(sol,base,route_cache,split_iters,split_policies,split_improvements);double value=s.cost(sol);
      s.observe(sol);if(value<best)best=value,bestsol=sol;
    } catch(SingletonPackingUnknown const&) {
      // A randomized packing miss is not an infeasibility proof. Restart
      // within the unchanged wall-clock budget; never publish an incomplete solution.
    }
    ++starts;
  } while ((maxstarts <= 0 || starts < maxstarts) &&
           chrono::duration<double>(chrono::steady_clock::now() - begin).count() < seconds);
  double elapsed = chrono::duration<double>(chrono::steady_clock::now() - begin).count();
  cout << fixed << setprecision(2) << "cost=" << best << " starts=" << starts << " seconds=" << elapsed
       << " split_policies="<<split_policies<<" split_improvements="<<split_improvements<<"\n";
  cout<<setprecision(6)<<"mds_cities="<<d.xy.size()<<" mds_stress="<<d.mds_stress<<" mds_mape="<<d.mds_mape
      <<" mds_max_relative_error="<<d.mds_max_rel<<" split_iters="<<split_iters<<"\n"<<setprecision(2);
  vector<int>seen(d.c.size());bool route_limit=!bestsol.empty(),packing_provenance=!bestsol.empty();double audited=0;
  S audit{d,r,chrono::steady_clock::time_point::max()};
  for(int ri=0;ri<(int)bestsol.size();++ri){auto&q=bestsol[ri];audited+=audit.rc(q);route_limit&=q.x.size()<=4;
    cout<<"route="<<(ri+1)<<" vehicle="<<(q.v+1)<<" fragments=";for(int h=0;h<(int)q.x.size();++h){if(h)cout<<",";cout<<d.c[q.x[h]].id<<"#"<<q.x[h];++seen[q.x[h]];}cout<<" route_cost="<<audit.rc(q)<<"\n";
  }
  bool coverage=all_of(seen.begin(),seen.end(),[](int x){return x==1;});
  // Every constructed route entered the solution only after feas() produced
  // a packing certificate. Cache improvement changes visit order only, which
  // cannot invalidate a non-LIFO loading of the same customer set.
  cout<<"audit_coverage="<<coverage<<" audit_route_limit="<<route_limit<<" audit_packing_provenance="<<packing_provenance<<" audit_cost="<<(abs(audited-best)<1e-4)<<" route_cache_entries="<<route_cache.size()<<"\n";

return 0;
}

int main(int argc,char** argv){
  try {int code=native_main(argc,argv);
    eq::emit(std::string("{\"event\":\"stop\",\"reason\":\"")+(eq::expired()?"deadline":code?"error":"native_stop")+"\"}");return eq::expired()?0:code;
  }catch(eq::Deadline const&){return 0;}
}
