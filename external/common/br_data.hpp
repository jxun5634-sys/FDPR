#pragma once
// Input, fleet, metric MDS and savings shared by the two biased-randomization methods.
#include <deque>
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
    if(!fixed_suborders)throw runtime_error("fixed inputs only");
    const int cap=n;
    if (cap < 1) return 0;
    for (int k = 0; k < n; k += cap) {
      int h = min(cap, n - k);
      d.c.push_back({t[0], t[2], t[3], z, vector<It>(h, {l, w, z / n})});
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
static bool pack(const vector<It>& items,const V& v,mt19937&) {
  eq::checkpoint();
  return unified_combo::pack(items,v.l,v.w,eq::last_layout);
}
struct SingletonPackingUnknown : runtime_error {
  explicit SingletonPackingUnknown(int order)
    : runtime_error("singleton packing search returned UNKNOWN, order="+to_string(order)) {}
};

static vector<Edge> savings_list(const D& d) {
  const auto& paths = industrial_paths::paths;
  vector<double> direct(d.c.size());
  for (int i = 0; i < int(d.c.size()); ++i)
    direct[i] = paths.distance({i}) * d.v.front().c;
  vector<Edge> base;
  base.reserve(d.c.size() * (d.c.size() - 1) / 2);
  for (int i = 0; i < int(d.c.size()); ++i) {
    eq::checkpoint();
    for (int j = i + 1; j < int(d.c.size()); ++j) {
      // The shared per-merge fee is constant for ranking. The full cost test
      // below uses the selected vehicle and includes the fee.
      double combined = d.v.front().c * paths.distance({i, j});
      base.push_back({i, j, direct[i] + direct[j] - combined});
    }
  }
  sort(base.begin(), base.end(), [](const Edge& a, const Edge& b) { return a.saving > b.saving; });
  return base;
}

static void init_geometry(D& d, const char* orders) {
  eq::set_phase("mds");
  auto cost_matrix = std::move(d.m);
  if (const char* path = std::getenv("EQ_GEOMETRY")) {
    D geometry;
    if (!load(orders, path, geometry)) throw runtime_error("missing geometry");
    d.m = std::move(geometry.m);
  } else d.m = cost_matrix;
  if (!build_metric_mds(d)) throw runtime_error("incomplete metric MDS matrix");
  d.m = std::move(cost_matrix);
}
