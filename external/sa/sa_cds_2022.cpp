// Candido and de Souza (2022) hybrid SA, independently migrated to C++.
// LenovoPoc/PocEval is deliberately not referenced in this source.
// Scenario adapters: open routes, unlimited fleet, rotation, <=4 orders/route,
// and 500 cost for each additional order.
#include "../common/combo_items.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
// Optional instrumentation is defined only by the separate timed entry point.
#ifndef SA_CHECKPOINT
#define SA_CHECKPOINT() ((void)0)
#define SA_OBSERVE(solver, solution) ((void)0)
#define SA_PHASE(name) ((void)0)
#define SA_PACK_WITNESS(layout) ((void)0)
#define SA_GRID_WITNESS(items, vehicle, direct) ((void)0)
#define SA_CACHE_WITNESS(key) ((void)0)
#endif
using namespace std;
constexpr double EPS = 1e-8, INF = 1e100;
struct Item {
  double l, w, weight;
  int visit = 0;
};
struct Customer {
  string id, start, end;
  vector<Item> items;
  double weight = 0;
};
struct Vehicle {
  int type;
  double q, l, w, v;
};
struct Rect {
  double x, y, w, l;
};
struct Route {
  vector<int> c;
  int v = 0;
};
using Solution = vector<Route>;
struct Data {
  vector<Customer> c;
  vector<Vehicle> v;
  map<pair<string, string>, double> d;
};

static vector<string> csv(const string& s) {
  vector<string> o;
  stringstream z(s);
  string x;
  while (getline(z, x, ',')) o.push_back(x);
  return o;
}
static bool load(const char* op, const char* dp, Data& x) {
  x.v = {{4, 8000, 7.2, 2.3, 5.5}, {3, 14000, 9.1, 2.3, 6.5}, {2, 24000, 12.1, 2.5, 9}, {1, 27000, 16.1, 2.5, 10}};
  ifstream fo(op);
  string s;
  if (!fo) return false;
  getline(fo, s);
  const char* fixed_flag = std::getenv("FDPR_FIXED_SUBORDERS");
  const bool fixed_suborders = fixed_flag && string(fixed_flag) == "1";
  while (getline(fo, s)) {
    SA_CHECKPOINT();
    auto f = csv(s);
    if (f.size() < 11) continue;
    int n = atoi(f[5].c_str());
    double wt = atof(f[6].c_str()), l = atof(f[8].c_str()), w = atof(f[9].c_str());
    if (n <= 0 || wt <= 0 || l <= 0 || w <= 0) continue;
    if(!fixed_suborders)throw runtime_error("fixed inputs only");
    const int cap=n;
    if (cap < 1) {
      cerr << "unloadable order " << f[0] << "\n";
      return false;
    }
    for (int k = 0; k < n; k += cap) {
      int take = min(cap, n - k);
      Customer c;
      c.id = f[0] + (n > cap ? "_sub_" + to_string(k / cap + 1) : "");
      c.start = f[2];
      c.end = f[3];
      c.weight = wt;
      c.items.assign(take, {l, w, wt / n});
      x.c.push_back(c);
    }
  }
  ifstream fd(dp);
  if (!fd) return false;
  getline(fd, s);
  while (getline(fd, s)) {
    SA_CHECKPOINT();
    auto f = csv(s);
    if (f.size() < 3) continue;
    double q = atof(f[2].c_str());
    x.d[{f[0], f[1]}] = q;
    x.d[{f[1], f[0]}] = q;
  }
  return !x.c.empty();
}
static double dist(const Data& d, const string& a, const string& b) {
  auto it = d.d.find({a, b});
  return it == d.d.end() ? 0 : it->second;
}
struct Solver {
  Data& d;
  mt19937 rng;
  unordered_map<string, bool> cache;
  explicit Solver(Data& dd, int seed) : d(dd), rng(seed) {
  }
  string key(const vector<int>& r, int v) {
    string s = to_string(v) + ":";
    auto ids=r; std::sort(ids.begin(),ids.end());
    for (int i : ids) s += to_string(i) + ",";
    return s;
  }
  bool feasible(const vector<int>& r, int vi) {
    SA_CHECKPOINT();
    if (r.empty() || r.size() > 4) return false;
    auto k = key(r, vi);
    auto z = cache.find(k);
    if (z != cache.end()) return z->second;
    const auto& v = d.v[vi];
    double wt = 0, area = 0;
    vector<Item> it;
    for (int position = 0; position < (int)r.size(); ++position) {
      int i = r[position];
      wt += d.c[i].weight;
      for (auto q : d.c[i].items) {
        area += q.l * q.w;
        q.visit = position;
        it.push_back(q);
      }
    }
    if (wt > v.q + EPS || area > v.l * v.w + EPS) return cache[k] = false;
#ifdef SA_TIMED_ENTRY
    auto& layout = timed_sa::last_layout;
#else
    unified_combo::Layout layout;
#endif
    if (!unified_combo::pack(it, v.l, v.w, layout)) return cache[k] = false;
    SA_CACHE_WITNESS(k);
    return cache[k]=true;
  }
  double route_cost(const Route& r) {
    if (r.c.empty()) return 0;
    const auto& v = d.v[r.v];
    double z = dist(d, d.c[r.c[0]].start, d.c[r.c[0]].end);
    for (int i = 1; i < (int)r.c.size(); ++i) z += dist(d, d.c[r.c[i - 1]].end, d.c[r.c[i]].end);
    return v.v * z + 500.0 * ((int)r.c.size() - 1);
  }
  double cost(const Solution& s) {
    double z = 0;
    for (auto& r : s) z += route_cost(r);
    return z;
  }
  bool valid(const Solution& s) {
    vector<int> seen(d.c.size());
    for (auto& r : s) {
      if (!feasible(r.c, r.v)) return false;
      for (int i : r.c)
        if (i < 0 || i >= (int)d.c.size() || seen[i]++) return false;
    }
    return accumulate(seen.begin(), seen.end(), 0) == (int)d.c.size();
  }
  bool customer_fits_basic(int customer, int vi) const {
    const auto& c = d.c[customer];
    const auto& v = d.v[vi];
    if (c.weight > v.q + EPS) return false;
    double area = 0;
    for (const auto& item : c.items) {
      area += item.l * item.w;
      bool direct = item.l <= v.l + EPS && item.w <= v.w + EPS;
      bool rotated = item.w <= v.l + EPS && item.l <= v.w + EPS;
      if (!direct && !rotated) return false;
    }
    return area <= v.l * v.w + EPS;
  }
  Solution initial() {
    Solution s;
    vector<vector<int>> groups(d.v.size());
    for (int x = 0; x < (int)d.c.size(); ++x) {
      int smallest = -1;
      for (int vi = 0; vi < (int)d.v.size(); ++vi)
        if (customer_fits_basic(x, vi)) {
          smallest = vi;
          break;
        }
      if (smallest < 0)
        throw runtime_error("hybrid SA initial solution cannot serve customer " + to_string(x));
      groups[smallest].push_back(x);
    }

    // Algorithm 1 prioritizes customers that require larger vehicles. Within
    // each group it chooses the feasible customer/route/position combination
    // with the minimum insertion cost. Unlimited fleet is represented by one
    // new-route candidate of every eligible vehicle type at every insertion.
    for (int group = (int)d.v.size() - 1; group >= 0; --group) {
      vector<int> todo = groups[group];
      // During insertion, a route only grows. Its size identifies its version
      // for this group. Store every position separately to preserve EPS ties.
      struct Prices { int version=-1; std::array<double,4> deltas{}; };
      std::vector<std::vector<Prices>> memo(d.c.size());
      for (int x:todo) memo[x].resize(s.size()+todo.size());
      while (!todo.empty()) {
        SA_CHECKPOINT();
        double best_delta = INF;
        int best_todo = -1, best_route = -1, best_pos = -1, best_vehicle = -1;
        for (int ti = 0; ti < (int)todo.size(); ++ti) {
          int x = todo[ti];
          for (int ri = 0; ri < (int)s.size(); ++ri) {
            const int count=int(s[ri].c.size());
            if (s[ri].v < group || count>=4) continue;
            auto& cell=memo[x][ri];
            if(cell.version!=count) {
              cell.version=count;
              cell.deltas.fill(INF);
              for(int pos=0;pos<=count;++pos) {
                Route candidate=s[ri];
                candidate.c.insert(candidate.c.begin()+pos,x);
                if(!feasible(candidate.c,candidate.v)) break; // order-independent loading
                cell.deltas[pos]=route_cost(candidate)-route_cost(s[ri]);
              }
            }
            for(int pos=0;pos<=count;++pos) {
              const double delta=cell.deltas[pos];
              if (delta < best_delta - EPS) {
                best_delta = delta;
                best_todo = ti;
                best_route = ri;
                best_pos = pos;
                best_vehicle = s[ri].v;
              }
            }
          }
          for (int vi = group; vi < (int)d.v.size(); ++vi) {
            if (!feasible({x}, vi)) continue;
            Route candidate{{x}, vi};
            double delta = route_cost(candidate);
            if (delta < best_delta - EPS) {
              best_delta = delta;
              best_todo = ti;
              best_route = -1;
              best_pos = 0;
              best_vehicle = vi;
            }
          }
        }
        if (best_todo < 0)
          throw runtime_error("hybrid SA initial solution construction failed");
        int x = todo[best_todo];
        if (best_route < 0)
          s.push_back({{x}, best_vehicle});
        else
          s[best_route].c.insert(s[best_route].c.begin() + best_pos, x);
        todo.erase(todo.begin() + best_todo);
      }
    }
    SA_OBSERVE(*this, s);
    return s;
  }
  Solution neighbor(Solution q) {
    SA_CHECKPOINT();
    if (q.empty()) return {};
    uniform_int_distribution<int> operation(0, 2);
    int op = operation(rng);
    if (op == 0) {
      uniform_int_distribution<int> route_pick(0, (int)q.size() - 1);
      int a = route_pick(rng);
      uniform_int_distribution<int> customer_pick(0, (int)q[a].c.size() - 1);
      int p = customer_pick(rng), x = q[a].c[p];
      int existing_targets = (int)q.size() - 1;
      uniform_int_distribution<int> target_pick(0, existing_targets + (int)d.v.size() - 1);
      int target = target_pick(rng);
      if (target < existing_targets) {
        int b = target >= a ? target + 1 : target;
        uniform_int_distribution<int> position_pick(0, (int)q[b].c.size());
        int pos = position_pick(rng);
        q[a].c.erase(q[a].c.begin() + p);
        q[b].c.insert(q[b].c.begin() + pos, x);
        if (q[a].c.empty()) q.erase(q.begin() + a);
      } else {
        int vi = target - existing_targets;
        q[a].c.erase(q[a].c.begin() + p);
        if (q[a].c.empty()) q.erase(q.begin() + a);
        q.push_back({{x}, vi});
      }
    } else {
      if (q.size() < 2) return {};
      uniform_int_distribution<int> route_pick(0, (int)q.size() - 1);
      int a = route_pick(rng), b = route_pick(rng);
      while (b == a) b = route_pick(rng);
      if (a > b) swap(a, b);
      if (op == 1) {
        uniform_int_distribution<int> pick_a(0, (int)q[a].c.size() - 1);
        uniform_int_distribution<int> pick_b(0, (int)q[b].c.size() - 1);
        swap(q[a].c[pick_a(rng)], q[b].c[pick_b(rng)]);
      } else {
        uniform_int_distribution<int> cut_a(0, (int)q[a].c.size());
        uniform_int_distribution<int> cut_b(0, (int)q[b].c.size());
        int i, j;
        do {
          i = cut_a(rng);
          j = cut_b(rng);
        } while (i == (int)q[a].c.size() && j == (int)q[b].c.size());
        vector<int> tail_a(q[a].c.begin() + i, q[a].c.end());
        vector<int> tail_b(q[b].c.begin() + j, q[b].c.end());
        q[a].c.erase(q[a].c.begin() + i, q[a].c.end());
        q[b].c.erase(q[b].c.begin() + j, q[b].c.end());
        q[a].c.insert(q[a].c.end(), tail_b.begin(), tail_b.end());
        q[b].c.insert(q[b].c.end(), tail_a.begin(), tail_a.end());
        if (q[b].c.empty()) q.erase(q.begin() + b);
        if (q[a].c.empty()) q.erase(q.begin() + a);
      }
    }
    if (!valid(q)) return {};
    SA_OBSERVE(*this, q);
    return q;
  }
  Route improve_route(Route route) {
    // Section 5.4 applies 1-Intra, 2-Intra, and 3-Intra in this order.
    // Each complete neighborhood is searched by best improvement until it
    // contains no improving move.
    for (int move = 0; move < 3; ++move) {
      bool improved = true;
      while (improved) {
        SA_CHECKPOINT();
        improved = false;
        Route best = route;
        double best_cost = route_cost(route);
        int n = (int)route.c.size();
        if (move == 0) {
          for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j) {
              if (i == j) continue;
              Route candidate = route;
              int x = candidate.c[i];
              candidate.c.erase(candidate.c.begin() + i);
              candidate.c.insert(candidate.c.begin() + j, x);
              double value = route_cost(candidate);
              if (value < best_cost - EPS && feasible(candidate.c, candidate.v)) {
                best = candidate;
                best_cost = value;
                improved = true;
              }
            }
        } else if (move == 1) {
          for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
              Route candidate = route;
              swap(candidate.c[i], candidate.c[j]);
              double value = route_cost(candidate);
              if (value < best_cost - EPS && feasible(candidate.c, candidate.v)) {
                best = candidate;
                best_cost = value;
                improved = true;
              }
            }
        } else {
          for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
              Route candidate = route;
              reverse(candidate.c.begin() + i, candidate.c.begin() + j + 1);
              double value = route_cost(candidate);
              if (value < best_cost - EPS && feasible(candidate.c, candidate.v)) {
                best = candidate;
                best_cost = value;
                improved = true;
              }
            }
        }
        if (improved) route = best;
      }
    }
    return route;
  }
  Solution local_search(Solution s) {
    for (auto& route : s) {
      route = improve_route(route);
      SA_OBSERVE(*this, s);
    }
    return s;
  }
  Solution local_search_changed(Solution s, const Solution& before) {
    for (auto& route : s) {
      bool unchanged = false;
      for (const auto& old : before)
        if (route.v == old.v && route.c == old.c) {
          unchanged = true;
          break;
        }
      if (!unchanged) {
        route = improve_route(route);
        SA_OBSERVE(*this, s);
      }
    }
    return s;
  }
  pair<Solution, double> run(int len) {
    if (len < 1) throw runtime_error("Len must be positive");
    SA_PHASE("initial_construction");
    Solution base = initial();
    SA_PHASE("initial_local_search");
    base = local_search(base);
    SA_PHASE("temperature_estimation");
    double base_value = cost(base), dmax = 0;

    // Algorithm 2 estimates Delta_max by a feasible random walk. Every
    // sampled feasible neighbor becomes the next sampling state, and an
    // improving sample replaces the post-initialization starting solution.
    Solution sample = base;
    double sample_value = base_value;
    int feasible_moves = 0, attempts = 0;
    while (feasible_moves < len && attempts < 10 * len) {
      SA_CHECKPOINT();
      ++attempts;
      auto q = neighbor(sample);
      if (q.empty()) continue;
      q = local_search_changed(q, sample);
      double value = cost(q);
      dmax = max(dmax, abs(value - sample_value));
      sample = q;
      sample_value = value;
      ++feasible_moves;
      if (value < base_value - EPS) {
        base = q;
        base_value = value;
      }
    }

    const double p0 = 0.10;
    double T = dmax > EPS ? -dmax / log(p0) : 0.01;
    Solution cur = base, best = base;
    double cv = base_value, bv = base_value;
    uniform_real_distribution<double> u(0, 1);
    SA_PHASE("annealing");
    while (T > .01) {
      SA_CHECKPOINT();
      int good = 0, tries = 0;
      while (good < len && tries < 10 * len) {
        SA_CHECKPOINT();
        ++tries;
        auto q = neighbor(cur);
        if (q.empty()) continue;
        q = local_search_changed(q, cur);
        double v = cost(q);
        ++good;
        if (v < cv || u(rng) < exp(-(v - cv) / T)) {
          cur = q;
          cv = v;
          if (cv < bv - EPS) best = cur, bv = cv;
        }
      }
      T *= .9;
    }
    return {best, bv};
  }
};
#ifndef SA_TIMED_ENTRY
int main(int argc, char** argv) {
  if (argc < 3) {
    cerr << "usage: sa_cds_2022 orders.csv distance.csv [seed] [Len]\n";
    return 2;
  }
  Data d;
  if (!load(argv[1], argv[2], d)) {
    cerr << "load failed\n";
    return 3;
  }
  Solver s(d, argc > 3 ? atoi(argv[3]) : 42);
  int len = argc > 4 ? atoi(argv[4]) : 10000;
  auto a = s.run(len);
  bool ok = s.valid(a.first);
  cout << fixed << setprecision(2) << "customers=" << d.c.size() << " cost=" << a.second << " feasible=" << ok
       << " Len=" << len << "\n";
  // Verification build: always print route details for external audit.
  for (int i = 0; i < (int)a.first.size(); ++i) {
    auto& r = a.first[i];
    cout << "route=" << i << " type=" << r.v << " customers=";
    for (size_t k = 0; k < r.c.size(); ++k) {
      if (k) cout << ",";
      cout << r.c[k];
    }
    cout << " pack=" << s.feasible(r.c, r.v) << "\n";
  }
  if (!ok) {
    vector<int> seen(d.c.size());
    for (int i = 0; i < (int)a.first.size(); ++i) {
      auto& r = a.first[i];
      bool f = s.feasible(r.c, r.v);
      cout << " invalid_check route=" << i << " orders=" << r.c.size() << " type=" << r.v << " pack=" << f << "\n";
      for (int x : r.c)
        if (x >= 0 && x < (int)seen.size()) seen[x]++;
    }
    for (int i = 0; i < (int)seen.size(); ++i)
      if (seen[i] != 1) cout << " invalid_check customer=" << i << " count=" << seen[i] << "\n";
  }
}
#endif
