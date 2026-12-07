#include "budget_progress.hpp"
static long long ama_generations_started=0;
static double ama_last_report=-1;
static double ama_generation_progress=0;
static void ama_report(const char* stage) {
 std::ostringstream out;out<<"\"algorithm\":\"AMA-TIME\",\"stage\":\""<<stage<<"\",\"generations_started\":"<<ama_generations_started<<",\"generation_cap\":null,\"time_progress\":"<<budget::progress();budget::write(out.str());
}
// Sabar et al. (2020) adaptive MA. Project adapters: open routes, unlimited
// fleet, rotation, at most four orders per route, and 500 consolidation cost.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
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
};
using P = vector<int>;
struct DecRoute {
  vector<int> x;
  int v = -1;
  double cost = I;
};
static vector<string> sp(const string& s) {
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
    const auto& v = d.v.back();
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
struct Placed {
  double x, y, w, l;
};
struct PackCfg {
  bool random_order=false;
  vector<int> rules, share;
  unsigned seed=1;
};
static bool ov(double x, double y, double w, double l, const vector<Placed>& p) {
  for (auto& r : p)
    if (x < r.x + r.w - E && r.x < x + w - E && y < r.y + r.l - E && r.y < y + l - E) return 1;
  return 0;
}
static bool pack(vector<It> a, const V& v, const PackCfg& cfg) { eq::checkpoint();
  if(!a.empty()){
    bool same=true;for(auto&t:a)if(abs(t.l-a[0].l)>E||abs(t.w-a[0].w)>E){same=false;break;}
    if(same){int c1=(int)(v.l/a[0].l)*(int)(v.w/a[0].w),c2=(int)(v.l/a[0].w)*(int)(v.w/a[0].l);if(max(c1,c2)>=(int)a.size()){eq::grid(a,v,c1);return true;}}
  }
  mt19937 local(cfg.seed ^ (unsigned)(a.size()*2654435761u));
  if(cfg.random_order) shuffle(a.begin(),a.end(),local);
  else sort(a.begin(),a.end(),[](const It&x,const It&y){return x.l*x.w>y.l*y.w;});
  const vector<int>& rules=cfg.rules; const vector<int>& cut=cfg.share; int nr=rules.size();
  vector<Placed> p;
  for (int idx=0;idx<(int)a.size();++idx) {
      auto it=a[idx]; int pct=(100*idx)/max(1,(int)a.size()),acc=0,rule=rules.back();
      for(int h=0;h<nr;++h){acc+=cut[h];if(pct<acc){rule=rules[h];break;}}
      vector<pair<double, double>> q = {{0, 0}};
      for (auto& z : p) {
        q.push_back({z.x + z.w, z.y});
        q.push_back({z.x, z.y + z.l});
      }
      double bs = -I, bx = 0, by = 0, bw = 0, bl = 0;
      for (auto [x, y] : q)
        for (int ro = 0; ro < 2; ++ro) {
          double w = ro ? it.l : it.w, l = ro ? it.w : it.l;
          if (x + w > v.w + E || y + l > v.l + E || ov(x, y, w, l, p)) continue;
          double sc=0;
          if(rule==0)sc=-x*1e6-y; // minimum W coordinate
          else if(rule==1)sc=-y*1e6-x; // minimum L coordinate
          else if(rule==4){double mx=x+w,my=y+l;for(auto&z:p)mx=max(mx,z.x+z.w),my=max(my,z.y+z.l);sc=-mx*my;}
          else {
            if(rule==2)sc+=(abs(x)<E?l:0)+(abs(y)<E?w:0)+(abs(x+w-v.w)<E?l:0)+(abs(y+l-v.l)<E?w:0);
            for(auto&z:p){
              if(abs(x+w-z.x)<E||abs(z.x+z.w-x)<E)sc+=max(0.0,min(y+l,z.y+z.l)-max(y,z.y));
              if(abs(y+l-z.y)<E||abs(z.y+z.l-y)<E)sc+=max(0.0,min(x+w,z.x+z.w)-max(x,z.x));
            }
          }
          if (sc > bs) bs = sc, bx = x, by = y, bw = w, bl = l;
        }
      if (bs < -I / 2) {
        return false;
      }
      p.push_back({bx, by, bw, bl});
  }
  eq::capture(p);return true;
}
struct A {
  D& d;
  mt19937 r;
  double max_vt, min_vt;
  PackCfg cfg;
  unordered_map<string,double> gen_cost;
  unordered_map<string,vector<pair<int,int>>> gen_edges;
  A(D& x, int s, double maximum_vt, double minimum_vt)
      : d(x), r(s), max_vt(maximum_vt), min_vt(minimum_vt) {
    sample_pack_cfg();
  }
  void sample_pack_cfg(){
    gen_cost.clear();gen_edges.clear();
    uniform_real_distribution<double>u(0,1);cfg.random_order=u(r)<.5;cfg.seed=r();
    cfg.rules={0,1,2,3,4};shuffle(cfg.rules.begin(),cfg.rules.end(),r);
    int nr=uniform_int_distribution<int>(2,3)(r);cfg.rules.resize(nr);cfg.share.clear();int remain=100;
    for(int i=0;i<nr-1;++i){int hi=min(90,remain-5*(nr-i-1));int x=uniform_int_distribution<int>(5,hi)(r);cfg.share.push_back(x);remain-=x;}
    cfg.share.push_back(remain);
  }
  string k(const P& p) {
    string s;
    for (int x : p) s += to_string(x) + ",";
    return s;
  }
  bool segment(const P& p, int st, int end, DecRoute& out) {
    double wt=0; vector<It> items;
    for(int h=st;h<end;++h){int x=p[h];wt+=d.c[x].z;items.insert(items.end(),d.c[x].x.begin(),d.c[x].x.end());}
    auto dc=[&](const string&a,const string&b){auto q=d.m.find({a,b});return q==d.m.end()?0.0:q->second;};
    out={vector<int>(p.begin()+st,p.begin()+end),-1,I};
    for(int vi=0;vi<(int)d.v.size();++vi)if(wt<=d.v[vi].q+E&&pack(items,d.v[vi],cfg)){
      eq::remember(out.x,vi);double c=d.v[vi].c*dc(d.c[p[st]].a,d.c[p[st]].b)+500*(end-st-1);
      for(int h=st+1;h<end;++h)c+=d.v[vi].c*dc(d.c[p[h-1]].b,d.c[p[h]].b);
      if(c<out.cost)out.v=vi,out.cost=c;
    }
    return out.v>=0;
  }
  vector<DecRoute> decode(const P& p) {
    int n=p.size();vector<double>dp(n+1,I);vector<int>pre(n+1,-1),veh(n+1,-1);dp[0]=0;
    for(int end=1;end<=n;++end)for(int len=1;len<=4&&len<=end;++len){int st=end-len;DecRoute q;
      if(segment(p,st,end,q)&&dp[st]+q.cost<dp[end])dp[end]=dp[st]+q.cost,pre[end]=st,veh[end]=q.v;
    }
    vector<DecRoute> z;
    for(int end=n;end>0;){int st=pre[end];if(st<0)return {};DecRoute q;segment(p,st,end,q);q.v=veh[end];
      q.cost=d.v[q.v].c*(d.m.count({d.c[p[st]].a,d.c[p[st]].b})?d.m.at({d.c[p[st]].a,d.c[p[st]].b}):0.0)+500*(end-st-1);
      for(int h=st+1;h<end;++h)q.cost+=d.v[q.v].c*(d.m.count({d.c[p[h-1]].b,d.c[p[h]].b})?d.m.at({d.c[p[h-1]].b,d.c[p[h]].b}):0.0);
      z.push_back(q);end=st;
    }
    reverse(z.begin(),z.end());return z;
  }
  double ev(const P& p) {
    string key=k(p);auto hit=gen_cost.find(key);if(hit!=gen_cost.end())return hit->second;
    int n=p.size(); vector<double> dp(n+1,I);dp[0]=0;
    for(int end=1;end<=n;++end)for(int len=1;len<=4&&len<=end;++len){
      int st=end-len;DecRoute q;if(segment(p,st,end,q))dp[end]=min(dp[end],dp[st]+q.cost);
    }
    return gen_cost[key]=dp[n];
  }
  vector<pair<int,int>> edges(const P& p){
    string key=k(p);auto hit=gen_edges.find(key);if(hit!=gen_edges.end())return hit->second;
    vector<pair<int,int>>e;for(auto&q:decode(p)){e.push_back({-1,q.x.front()});for(int h=1;h<(int)q.x.size();++h)e.push_back(minmax(q.x[h-1],q.x[h]));}
    sort(e.begin(),e.end());return gen_edges[key]=e;
  }
};
struct BestSnapshot {
  bool valid = false;
  P chromosome;
  double cost = I;
  PackCfg pack_cfg;
  vector<DecRoute> routes;
};
static void consider_best(A& a, const P& candidate, BestSnapshot& best) {
  double cost = a.ev(candidate);
  if (!isfinite(cost) || cost >= I / 2 || (best.valid && cost >= best.cost - E)) return;
  vector<DecRoute> routes = a.decode(candidate);
  if (routes.empty()) return;
  double decoded_cost = 0;
  for (const auto& route : routes) decoded_cost += route.cost;
  if (abs(decoded_cost - cost) > 1e-5 * max(1.0, abs(cost))) return;
  best.valid = true;
  best.chromosome = candidate;
  best.cost = cost;
  best.pack_cfg = a.cfg;
  best.routes = move(routes);
  if(eq::enabled){vector<eq::Route> rs;for(auto const&r:best.routes)rs.push_back(eq::route(r.x,r.v,true));eq::publish(rs,best.cost,a.d.c.size());}
}
static P rnd(int n, mt19937& r) {
  P p(n);
  iota(p.begin(), p.end(), 0);
  shuffle(p.begin(), p.end(), r);
  return p;
}
static void fill_missing(P& z, vector<int>& used, const vector<P>& src) {
  vector<int> cand;
  for (auto& s : src)
    for (int v : s)
      if (!used[v] && find(cand.begin(), cand.end(), v) == cand.end()) cand.push_back(v);
  int q = 0;
  for (int i = 0; i < (int)z.size(); ++i)
    if (z[i] < 0 && q < (int)cand.size()) z[i] = cand[q], used[cand[q++]] = 1;
  for (int i = 0; i < (int)z.size(); ++i)
    if (z[i] < 0)
      for (int v = 0; v < (int)used.size(); ++v)
        if (!used[v]) {
          z[i] = v;
          used[v] = 1;
          break;
        }
}
static P cx(const P& a, const P& b, const P& c, int op, mt19937& r) {
  int n = a.size();
  P z(n, -1);
  vector<int> u(n);
  uniform_real_distribution<double> q(0, 1);
  if (op == 0) {
    uniform_int_distribution<int> d(0, n - 2);
    int l = d(r), h = uniform_int_distribution<int>(l + 1, n - 1)(r);
    for (int i = l; i <= h; ++i) z[i] = c[i], u[c[i]] = 1;
    for(int i=0;i<n;++i)if(z[i]<0){int v=q(r)<.5?a[i]:b[i];if(!u[v])z[i]=v,u[v]=1;}
    fill_missing(z, u, {a, b});
  } else if (op == 1) {
    int mid=n/2,l=uniform_int_distribution<int>(0,mid)(r),h=uniform_int_distribution<int>(mid,n-1)(r);
    for (int i = l; i <= h; ++i) z[i] = c[i], u[c[i]] = 1;
    int pa = 0, pb = 0;
    for (int i = 0; i < l; ++i) {
      while (pa < n && u[a[pa]]) ++pa;
      if (pa < n) z[i] = a[pa], u[a[pa++]] = 1;
    }
    for (int i = h + 1; i < n; ++i) {
      while (pb < n && u[b[pb]]) ++pb;
      if (pb < n) z[i] = b[pb], u[b[pb++]] = 1;
    }
    fill_missing(z, u, {a, b, c});
  } else if (op == 2) {
    for (int i = 0; i < n; ++i) {
      double x = q(r);
      int v = x < .2 ? a[i] : (x < .4 ? b[i] : c[i]);
      if (!u[v]) z[i] = v, u[v] = 1;
    }
    fill_missing(z, u, {c, a, b});
  } else {
    int out=0,pc=0;
    auto put=[&](int v){if(out<n&&!u[v])z[out++]=v,u[v]=1;};
    auto successor=[&](const P&p,int anchor){int k=find(p.begin(),p.end(),anchor)-p.begin();for(int step=1;step<=n;++step){int v=p[(k+step)%n];if(!u[v])return v;}return -1;};
    while(out<n){while(pc<n&&u[c[pc]])++pc;if(pc>=n)break;int anchor=c[pc++];put(anchor);int v=successor(a,anchor);if(v>=0)put(v);v=successor(b,anchor);if(v>=0)put(v);}
    fill_missing(z, u, {a, b, c});
  }
  return z;
}
static double diversity(A& alg,const P& s, const vector<P>& pop) {
  double ans = 0;
  auto a=alg.edges(s);
  for (auto& t : pop) {
    auto b=alg.edges(t);
    vector<pair<int,int>> in,un;set_intersection(a.begin(),a.end(),b.begin(),b.end(),back_inserter(in));set_union(a.begin(),a.end(),b.begin(),b.end(),back_inserter(un));
    ans += un.empty()?0.0:1.0-in.size()/(double)un.size();
  }
  return ans / max(1, (int)pop.size());
}
static double fit(A& a, const P& s, const vector<P>& pop, int g, int G) {
  double phi=a.ev(s),psi=max(1e-6,diversity(a,s,pop));
  double vt=(a.max_vt-a.min_vt)*(1.0-ama_generation_progress)+a.min_vt;
  double w=vt>E?vt:1.0,w2=abs(w-1.0)<E?0:1;
  return w*phi+w2/psi;
}
static int ucb(const vector<double>& im, const vector<int>& used) {
  for (int i = 0; i < (int)used.size(); ++i)
    if (used[i] == 0) return i;
  int sum = accumulate(used.begin(), used.end(), 0), z = 0;
  double best = -I;
  for (int i = 0; i < (int)im.size(); ++i) {
    double q = im[i] + 8 * sqrt(2 * log((double)sum) / max(1, used[i]));
    if (q > best) best = q, z = i;
  }
  return z;
}
static P local(A& a, P cur, const vector<P>& pop, int g, int G, int kind) {
  double f = fit(a, cur, pop, g, G), level = f, best = f;
  uniform_int_distribution<int> d(0, (int)cur.size() - 1);
  uniform_real_distribution<double> u(0, 1);
  int lim = 1000, nonimp=0;
  double temp = .5 * f;
  for (int k = 0; k < lim && temp > 1e-5; ++k) {
    P q = cur;
    int i = d(a.r), j = d(a.r);
    while (j == i) j = d(a.r);
    int customer=q[i];q.erase(q.begin()+i);if(j>i)--j;q.insert(q.begin()+j,customer);
    double v = fit(a, q, pop, g, G);
    bool ok = kind == 0 ? v < f : kind == 1 ? (v < f || v < level) : (v < f || u(a.r) < exp(-(v - f) / temp));
    if (ok) cur = q, f = v;
    if(kind==0){if(v+E<best)nonimp=0;else ++nonimp;if(nonimp>=10)break;}
    best = min(best, v);
    if (kind == 1) {
      level -= (f - best) / 1000.0 + E;
      if (level < best) break;
    }
    temp *= .85;if(kind==2&&temp<1e-9)break;
  }
  return cur;
}
static P frequency_parent(const vector<P>& pop, mt19937& r){
  int n=pop[0].size();vector<vector<int>>f(n,vector<int>(n));
  for(auto&p:pop)for(int j=0;j<n;++j)++f[p[j]][j];
  P z(n,-1);vector<int>used(n);
  for(int j=0;j<n;++j){vector<int>cand,weight;for(int c=0;c<n;++c)if(!used[c])cand.push_back(c),weight.push_back(max(1,f[c][j]));
    discrete_distribution<int>pick(weight.begin(),weight.end());int c=cand[pick(r)];z[j]=c;used[c]=1;}
  return z;
}
int native_main(int ac, char** av) {
  if (ac < 3) {
    cerr << "usage: ma_sabar_2020 orders distance [seed] [gens] [max_vt=0.8] [min_vt=-0.2]\n";
    return 2;
  }
  D d;
  if (!load(av[1], av[2], d)) return 3;
  int seed = ac > 3 ? atoi(av[3]) : 42, G = ac > 4 ? atoi(av[4]) : 150;
  double max_vt = ac > 5 ? atof(av[5]) : 0.8, min_vt = ac > 6 ? atof(av[6]) : -0.2;
  if (!(max_vt > min_vt)) {
    cerr << "max_vt must be greater than min_vt\n";
    return 2;
  }
  A a(d, seed, max_vt, min_vt);
  mt19937& r = a.r;
  vector<P> p;
  for (int i = 0; i < 20; ++i) p.push_back(rnd(d.c.size(), r));
  vector<double> im(4, .25), lsim(3, 0.0);
  vector<int> us(4, 1), lsus(3, 0);
  BestSnapshot best;
  for (const auto& individual : p) consider_best(a, individual, best);
  uniform_real_distribution<double> u(0, 1);
  for (int g = 1; ; ++g) { eq::set_phase("memetic_search");eq::checkpoint();
    ama_generation_progress=budget::progress();++ama_generations_started;if(eq::elapsed()-ama_last_report>=.25){ama_report("EVOLVING");ama_last_report=eq::elapsed();}
    a.sample_pack_cfg();
    for (const auto& individual : p) consider_best(a, individual, best);
    auto pick = [&]() {
      uniform_int_distribution<int> x(0, 19);
      int i = x(r), j = x(r);
      return fit(a, p[i], p, g, G) < fit(a, p[j], p, g, G) ? i : j;
    };
    int i = pick(), j = pick();
    P p3=frequency_parent(p,r);
    consider_best(a, p3, best);
    bool crossed = u(r) < .8;
    int op = -1;
    P q = p[i];
    if (crossed) {
      op = ucb(im, us);
      q = cx(p[i], p[j], p3, op, r);
      double pf = min({a.ev(p[i]), a.ev(p[j]), a.ev(p3)});
      double cf_cross = a.ev(q);
      double div = diversity(a, q, p);
      double delta = (pf - cf_cross) / max(E, pf + cf_cross);
      double it = ama_generation_progress;
      if (cf_cross < pf) {
        im[op] += delta + div;
        for (int z = 0; z < 4; ++z)
          if (z != op) im[z] = max(1e-6, im[z] - delta / 3);
      } else {
        im[op] = max(1e-6, im[op] - abs(delta * it));
        for (int z = 0; z < 4; ++z)
          if (z != op) im[z] += abs(delta * it) / 3;
      }
      ++us[op];
      consider_best(a, q, best);
    }
    if (u(r) < .03 && q.size() > 1) {
      uniform_int_distribution<int> x(0, (int)q.size() - 1);
      int h = x(r), k = x(r);
      swap(q[h], q[k]);
    }
    double cf = a.ev(q);
    consider_best(a, q, best);
    int worst = 0;
    for (int z = 1; z < 20; ++z)
      if (fit(a, p[z], p, g, G) > fit(a, p[worst], p, g, G)) worst = z;
    bool inserted = fit(a, q, p, g, G) < fit(a, p[worst], p, g, G);
    if (inserted)
      p[worst] = q;
    else {
      int li = ucb(lsim, lsus);
      P z = local(a, q, p, g, G, li);
      double zc = a.ev(z);
      double improve = max(0.0, (cf - zc) / max(E, abs(cf)) * 100);
      lsus[li]++;
      lsim[li] += improve;
      consider_best(a, z, best);
      worst = 0;
      for (int h = 1; h < 20; ++h)
        if (a.ev(p[h]) > a.ev(p[worst])) worst = h;
      if (a.ev(z) < a.ev(p[worst])) p[worst] = z;
    }
  }
  if (!best.valid) {
    cerr << "no finite solution found\n";
    return 4;
  }
  cout << fixed << setprecision(2) << "cost=" << best.cost << " generations=" << G
       << " offspring_candidates=" << G << " max_vt=" << max_vt << " min_vt=" << min_vt << "\n";
  cout << "best_pack_random_order=" << best.pack_cfg.random_order
       << " best_pack_seed=" << best.pack_cfg.seed << " best_pack_rules=";
  for (int i = 0; i < (int)best.pack_cfg.rules.size(); ++i) {
    if (i) cout << ",";
    cout << best.pack_cfg.rules[i];
  }
  cout << " best_pack_shares=";
  for (int i = 0; i < (int)best.pack_cfg.share.size(); ++i) {
    if (i) cout << ",";
    cout << best.pack_cfg.share[i];
  }
  cout << "\n";
  vector<int>seen(d.c.size());bool route_limit=!best.routes.empty(),packing=!best.routes.empty();double audited=0;
  for(int ri=0;ri<(int)best.routes.size();++ri){auto&q=best.routes[ri];audited+=q.cost;route_limit&=q.x.size()<=4;
    cout<<"route="<<(ri+1)<<" vehicle="<<(q.v+1)<<" fragments=";
    for(int h=0;h<(int)q.x.size();++h){if(h)cout<<",";cout<<d.c[q.x[h]].id<<"#"<<q.x[h];++seen[q.x[h]];}cout<<" route_cost="<<q.cost<<"\n";
    double weight=0;vector<It> items;for(int fragment:q.x){weight+=d.c[fragment].z;items.insert(items.end(),d.c[fragment].x.begin(),d.c[fragment].x.end());}
    packing&=q.v>=0&&q.v<(int)d.v.size()&&weight<=d.v[q.v].q+E&&pack(items,d.v[q.v],best.pack_cfg);
  }
  bool coverage=all_of(seen.begin(),seen.end(),[](int x){return x==1;});
  cout<<"audit_coverage="<<coverage<<" audit_route_limit="<<route_limit<<" audit_packing="<<packing<<" audit_cost="<<(abs(audited-best.cost)<1e-4)<<"\n";

return 0;
}

int main(int argc,char** argv){
  try {int code=native_main(argc,argv);
    eq::emit(std::string("{\"event\":\"stop\",\"reason\":\"")+(eq::expired()?"deadline":code?"error":"native_stop")+"\"}");return eq::expired()?0:code;
  }catch(eq::Deadline const&){ama_report("DEADLINE");return 0;}
}
