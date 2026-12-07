// Candido and de Souza (2022) hybrid SA, independently migrated to C++.
// LenovoPoc/PocEval is deliberately not referenced in this source.
// Scenario adapters: open routes, unlimited fleet, rotation, <=4 orders/route,
// and 500 cost for each additional order.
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
    const auto& mx = x.v.back();
    int byW = (int)floor(mx.q / (wt / n)), byA = (int)floor(mx.l * mx.w / (l * w));
    int byG = max((int)floor(mx.l / l) * (int)floor(mx.w / w), (int)floor(mx.l / w) * (int)floor(mx.w / l));
    int cap = fixed_suborders ? n : min({byW, byA, byG});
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
      c.weight = take * wt / n;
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
static bool overlap(const Rect& a, const Rect& b) {
  return a.x < b.x + b.w - EPS && b.x < a.x + a.w - EPS && a.y < b.y + b.l - EPS && b.y < a.y + a.l - EPS;
}
static double touch(const Rect& r, const vector<Rect>& p, double W, double L, bool walls) {
  double z = 0;
  if (walls) {
    if (abs(r.x) < EPS || abs(r.x + r.w - W) < EPS) z += r.l;
    if (abs(r.y) < EPS || abs(r.y + r.l - L) < EPS) z += r.w;
  }
  for (auto& q : p) {
    if (abs(r.x + r.w - q.x) < EPS || abs(q.x + q.w - r.x) < EPS)
      z += max(0.0, min(r.y + r.l, q.y + q.l) - max(r.y, q.y));
    if (abs(r.y + r.l - q.y) < EPS || abs(q.y + q.l - r.y) < EPS)
      z += max(0.0, min(r.x + r.w, q.x + q.w) - max(r.x, q.x));
  }
  return z;
}
struct Placement {
  int item = -1;
  double x = 0, y = 0, w = 0, l = 0, score = 0;
  bool set = false;
};
static bool point_occupied(double x, double y, const vector<Rect>& placed) {
  for (const auto& r : placed)
    if (x >= r.x - EPS && x < r.x + r.w - EPS && y >= r.y - EPS && y < r.y + r.l - EPS)
      return true;
  return false;
}
static void update_points(vector<pair<double, double>>& points, const Rect& q,
                          const vector<Rect>& placed, double W, double L) {
  points.push_back({q.x + q.w, q.y});
  points.push_back({q.x, q.y + q.l});
  vector<pair<double, double>> clean;
  for (auto pt : points) {
    if (pt.first < -EPS || pt.second < -EPS || pt.first > W - EPS || pt.second > L - EPS) continue;
    if (point_occupied(pt.first, pt.second, placed)) continue;
    bool duplicate = false;
    for (auto old : clean)
      if (abs(old.first - pt.first) <= EPS && abs(old.second - pt.second) <= EPS) {
        duplicate = true;
        break;
      }
    if (!duplicate) clean.push_back(pt);
  }
  points.swap(clean);
}
static bool fits(const Rect& q, const vector<Rect>& placed, double W, double L) {
  if (q.x < -EPS || q.y < -EPS || q.x + q.w > W + EPS || q.y + q.l > L + EPS) return false;
  for (const auto& r : placed)
    if (overlap(q, r)) return false;
  return true;
}
static bool better_position(const Placement& a, const Placement& b, int rule) {
  if (!b.set) return true;
  if (rule == 0) {
    if (abs(a.x - b.x) > EPS) return a.x < b.x;
    if (abs(a.y - b.y) > EPS) return a.y < b.y;
  } else if (rule == 1) {
    if (abs(a.y - b.y) > EPS) return a.y < b.y;
    if (abs(a.x - b.x) > EPS) return a.x < b.x;
  } else if (rule == 4 || rule == 5) {
    if (abs(a.score - b.score) > EPS) return a.score < b.score;
  } else {
    if (abs(a.score - b.score) > EPS) return a.score > b.score;
  }
  if (a.item != b.item) return a.item < b.item;
  if (abs(a.y - b.y) > EPS) return a.y < b.y;
  if (abs(a.x - b.x) > EPS) return a.x < b.x;
  if (abs(a.l - b.l) > EPS) return a.l > b.l;
  return a.w > b.w + EPS;
}
static Placement best_placement(const vector<Item>& items, const vector<int>& candidates,
                                const vector<pair<double, double>>& points,
                                const vector<Rect>& placed, double W, double L,
                                int rule, bool rotate) {
  Placement best;
  double usedW = 0, usedL = 0;
  for (const auto& r : placed) {
    usedW = max(usedW, r.x + r.w);
    usedL = max(usedL, r.y + r.l);
  }
  for (int idx : candidates)
    for (auto pt : points)
      for (int rot = 0; rot < (rotate ? 2 : 1); ++rot) {
        SA_CHECKPOINT();
        double w = rot ? items[idx].l : items[idx].w;
        double l = rot ? items[idx].w : items[idx].l;
        if (rot && abs(items[idx].l - items[idx].w) <= EPS) continue;
        Rect q{pt.first, pt.second, w, l};
        if (!fits(q, placed, W, L)) continue;
        Placement cur;
        cur.item = idx;
        cur.x = q.x;
        cur.y = q.y;
        cur.w = q.w;
        cur.l = q.l;
        cur.set = true;
        if (rule == 2)
          cur.score = touch(q, placed, W, L, true);
        else if (rule == 3 || rule == 6)
          cur.score = touch(q, placed, W, L, rule == 6);
        else if (rule == 4)
          cur.score = (W - q.x) * (L - q.y);
        else if (rule == 5)
          cur.score = max(usedW, q.x + q.w) * max(usedL, q.y + q.l);
        else if (rule == 7) {
          double touching = touch(q, placed, W, L, true);
          cur.score = touching <= EPS ? INF : 2.0 * (q.w + q.l) / touching;
        }
        if (better_position(cur, best, rule)) best = cur;
      }
  return best;
}
// Heur1--Heur6 place a predefined item. Heur7 and Heur8 jointly select
// the next item and its position, as specified in Section 5.1 of the paper.
static bool pack_fixed_order(const vector<Item>& items, double L, double W,
                             int rule, bool rotate) {
  vector<Rect> placed;
  vector<pair<double, double>> points = {{0, 0}};
  for (int i = 0; i < (int)items.size(); ++i) {
    auto q = best_placement(items, {i}, points, placed, W, L, rule, rotate);
    if (!q.set) return false;
    Rect r{q.x, q.y, q.w, q.l};
    placed.push_back(r);
    update_points(points, r, placed, W, L);
  }
  SA_PACK_WITNESS(placed);
  return true;
}
static bool pack_select_item(const vector<Item>& items, double L, double W,
                             int rule, bool rotate) {
  vector<Rect> placed;
  vector<pair<double, double>> points = {{0, 0}};
  vector<int> remaining(items.size());
  iota(remaining.begin(), remaining.end(), 0);
  while (!remaining.empty()) {
    auto q = best_placement(items, remaining, points, placed, W, L, rule, rotate);
    if (!q.set) return false;
    Rect r{q.x, q.y, q.w, q.l};
    placed.push_back(r);
    update_points(points, r, placed, W, L);
    remaining.erase(find(remaining.begin(), remaining.end(), q.item));
  }
  SA_PACK_WITNESS(placed);
  return true;
}
struct Solver {
  Data& d;
  mt19937 rng;
  unordered_map<string, bool> cache;
  explicit Solver(Data& dd, int seed) : d(dd), rng(seed) {
  }
  string key(const vector<int>& r, int v) {
    string s = to_string(v) + ":";
    for (int i : r) s += to_string(i) + ",";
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
    // Rotation adapter: for identical items, a full-grid arrangement is a
    // constructive positive certificate. It prevents orientation tie-breaking
    // in the paper's fixed-orientation heuristics from causing false negatives.
    if (!it.empty()) {
      bool identical = true;
      for (const auto& item : it)
        if (abs(item.l - it[0].l) > EPS || abs(item.w - it[0].w) > EPS) {
          identical = false;
          break;
        }
      if (identical) {
        int direct = (int)floor((v.l + EPS) / it[0].l) * (int)floor((v.w + EPS) / it[0].w);
        int rotated = (int)floor((v.l + EPS) / it[0].w) * (int)floor((v.w + EPS) / it[0].l);
        if (max(direct, rotated) >= (int)it.size()) {
          SA_GRID_WITNESS(it, v, direct);
          SA_CACHE_WITNESS(k);
          return cache[k] = true;
        }
      }
    }
    vector<vector<Item>> orders;
    auto byL = it;
    stable_sort(byL.begin(), byL.end(), [](const auto& a, const auto& b) { return a.l > b.l; });
    orders.push_back(byL);
    auto byW = it;
    stable_sort(byW.begin(), byW.end(), [](const auto& a, const auto& b) { return a.w > b.w; });
    orders.push_back(byW);
    auto byArea = it;
    stable_sort(byArea.begin(), byArea.end(), [](const auto& a, const auto& b) {
      return a.l * a.w > b.l * b.w;
    });
    orders.push_back(byArea);
    for (int tie = 0; tie < 3; ++tie) {
      auto seq = it;
      stable_sort(seq.begin(), seq.end(), [tie](const auto& a, const auto& b) {
        if (a.visit != b.visit) return a.visit > b.visit;
        if (tie == 0) return a.l > b.l;
        if (tie == 1) return a.w > b.w;
        return a.l * a.w > b.l * b.w;
      });
      orders.push_back(seq);
    }
    // The original paper fixes item orientation. Rotation is the explicit
    // engineering adapter requested for this project.
    for (int h = 0; h < 6; ++h)
      for (const auto& o : orders)
        if (pack_fixed_order(o, v.l, v.w, h, true)) { SA_CACHE_WITNESS(k); return cache[k] = true; }
    if (pack_select_item(it, v.l, v.w, 6, true)) { SA_CACHE_WITNESS(k); return cache[k] = true; }
    if (pack_select_item(it, v.l, v.w, 7, true)) { SA_CACHE_WITNESS(k); return cache[k] = true; }
    return cache[k] = false;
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
      while (!todo.empty()) {
        double best_delta = INF;
        int best_todo = -1, best_route = -1, best_pos = -1, best_vehicle = -1;
        for (int ti = 0; ti < (int)todo.size(); ++ti) {
          int x = todo[ti];
          for (int ri = 0; ri < (int)s.size(); ++ri) {
            if (s[ri].v < group) continue;
            for (int pos = 0; pos <= (int)s[ri].c.size(); ++pos) {
              Route candidate = s[ri];
              candidate.c.insert(candidate.c.begin() + pos, x);
              if (!feasible(candidate.c, candidate.v)) continue;
              double delta = route_cost(candidate) - route_cost(s[ri]);
              if (delta < best_delta - EPS) {
                best_delta = delta;
                best_todo = ti;
                best_route = ri;
                best_pos = pos;
                best_vehicle = candidate.v;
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
