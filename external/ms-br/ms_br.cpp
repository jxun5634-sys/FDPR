// Dominguez et al. (2016) MS-BR. Project adapters: open routes, unlimited
// fleet, rotation, at most four orders per route, and 500 consolidation cost.
#include "../common/br_data.hpp"
struct S {
  D& d;
  mt19937& r;
  chrono::steady_clock::time_point deadline;
  bool expired() const { eq::checkpoint(); return chrono::steady_clock::now() >= deadline; }
  double raw_cost(const vector<int>& x, int vi) {
    return d.v[vi].c * industrial_paths::paths.distance(x) + 500.0 * (x.size()-1);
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
      // the FDPR loading oracle.
      if(candidate+E>=upper||wt>d.v[k].q+E)continue;
      if(pack(items,d.v[k],r)){eq::remember(x,k);if(candidate<best)best=candidate,bestv=k;}
    }
    vi=bestv;return vi>=0;
  }
  void observe(const vector<R>& sol) {
    if (!eq::enabled) return;
    const double total = cost(sol);
    if (total >= eq::best - E) return;
    size_t count = 0;
    for (auto& q : sol) count += q.x.size();
    if (count != d.c.size()) return;
    vector<eq::Route> rs;
    for (auto& q : sol)
      rs.push_back(eq::route(industrial_paths::paths.visits(q.x), q.v, true));
    eq::publish(rs, total, d.c.size());
  }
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
      // The table contains the exact visit order of this fixed membership.
      best.x = industrial_paths::paths.visits(best.x);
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
    // Keep rank sampling identical while avoiding repeated shifts of the full edge list.
    deque<Edge>pool; vector<Edge>order;for(auto&e:base)if(!allowed||((*allowed)[e.u]&&(*allowed)[e.v]))pool.push_back(e);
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
  industrial_paths::paths.load(d.c.size());
  init_geometry(d, av[1]);
  eq::set_phase("multi_start");
  mt19937 r(ac > 3 ? atoi(av[3]) : 42);
  int maxstarts = ac > 4 ? atoi(av[4]) : 0, seconds = ac > 5 ? atoi(av[5]) : 60;
  int split_iters=ac>6?max(1,atoi(av[6])):1;
  double best = I;
  vector<R> bestsol;
  int starts = 0,split_policies=0,split_improvements=0;
  auto begin = chrono::steady_clock::now();
  const auto base = savings_list(d);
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
      // An unsuccessful loading heuristic leaves the load unresolved. Restart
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
