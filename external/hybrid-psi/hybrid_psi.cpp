// Hybrid PSI adapted from Wu et al. (2022).
#include "industrial.hpp"
#include <array>
#ifndef PSI_ROUTE_CACHE_CAP
#define PSI_ROUTE_CACHE_CAP 8000000
#endif

#include "mshprp_packing_adapter.hpp"
class HybridPSI {
 public:
  HybridPSI(const Data& data, int seed) : data_(data), rng_(seed) {
  }

  Decoded solve(int population_size, int iter_max) {
    const int n = static_cast<int>(data_.customers.size());
    vector<vector<int>> population(population_size, vector<int>(n));
    for (vector<int>& particle : population) {
      iota(particle.begin(), particle.end(), 0);
      shuffle(particle.begin(), particle.end(), rng_);
    }
    vector<vector<int>> personal_best(population_size);
    vector<double> personal_cost(population_size, INF);
    vector<int> global_best;
    double global_cost = INF;

    // Algorithm 1 initialization: locally optimize and evaluate every particle
    // before the first position update.
    for (int p = 0; p < population_size; ++p) {
      two_opt(population[p]);
      const double current = decode(population[p]).cost;
      personal_best[p] = population[p];
      personal_cost[p] = current;
      if (current < global_cost) global_cost = current, global_best = population[p];
    }

    // Algorithm 1 numbers the initialized population as iteration 1 and runs
    // position updates for j = 2,...,IterMax.
    for (int iteration = 2; iteration <= iter_max && !global_best.empty(); ++iteration) {
      const int pc = variation_length(9, 3, iteration, iter_max, n);
      const int pm = variation_length(9, 3, iteration, iter_max, n);
      for (int p = 0; p < population_size; ++p) {
        vector<int> updated;
        if (population[p] == global_best && population[p] == personal_best[p]) {
          updated = population[p];
          mutate(updated, pm);
        } else if (population[p] == personal_best[p]) {
          updated = crossover(population[p], global_best, pc);
        } else {
          updated = crossover(population[p], personal_best[p], pc);
          updated = crossover(updated, global_best, pc);
        }
        two_opt(updated);
        population[p] = move(updated);
        const double current = decode(population[p]).cost;
        if (current < personal_cost[p]) {
          personal_cost[p] = current;
          personal_best[p] = population[p];
        }
        if (current < global_cost) {
          global_cost = current;
          global_best = population[p];
        }
      }
    }
    return decode(global_best);
  }

#ifdef PSI_REVERSE_TEST
  void audit_reversal_costs(vector<int> order) {
    const int n = static_cast<int>(order.size());
    vector<double> prefix, suffix, scratch(n + 1, INF);
    prepare_reversal_labels(order, prefix, suffix);
    double largest_difference = 0.0;
    int checked = 0;
    for (int i = 0; i < n - 1; ++i)
      for (int j = i + 1; j < n; ++j) {
        vector<int> candidate = order;
        reverse(candidate.begin() + i, candidate.begin() + j + 1);
        const double quick = reversal_cost(candidate, i, j, prefix, suffix, scratch);
        const double full = decode(candidate).cost;
        if (isfinite(quick) != isfinite(full)) throw runtime_error("reversal feasibility mismatch");
        if (isfinite(full)) {
          const double difference = abs(quick - full);
          largest_difference = max(largest_difference, difference);
          if (difference > 1e-7 * max(1.0, abs(full)))
            throw runtime_error("reversal cost mismatch at " + to_string(i) + "," + to_string(j));
        }
        ++checked;
      }
    cout << "reverse_audit_checked=" << checked << " max_absolute_error="
         << setprecision(17) << largest_difference << '\n';
  }
#endif

 private:
  const Data& data_;
  mt19937 rng_;
  struct RouteKey {
    array<int, 4> customers{-1, -1, -1, -1};
    int length = 0;
    bool operator==(const RouteKey& other) const {
      return length == other.length && customers == other.customers;
    }
  };
  struct RouteKeyHash {
    size_t operator()(const RouteKey& key) const {
      size_t hash = static_cast<size_t>(key.length);
      for (int id : key.customers)
        hash = hash * static_cast<size_t>(1315423911U) + static_cast<size_t>(id + 1);
      return hash;
    }
  };
  unordered_map<RouteKey, pair<double, int>, RouteKeyHash> route_cache_;

  static int variation_length(int maximum, int minimum, int iteration, int iter_max, int particle_size) {
    const double raw = maximum - (maximum - minimum) * static_cast<double>(iteration) / max(1, iter_max);
    return max(1, min(particle_size, static_cast<int>(floor(raw + EPS))));
  }

  RouteKey cache_key(const vector<int>& order, int begin, int end) const {
    RouteKey key;
    key.length = end - begin + 1;
    for (int i = begin; i <= end; ++i) key.customers[i - begin] = order[i];
    return key;
  }

  pair<double, int> route_choice(const vector<int>& order, int begin, int end) {
    const RouteKey key = cache_key(order, begin, end);
    const auto cached = route_cache_.find(key);
    if (cached != route_cache_.end()) return cached->second;
    double weight = 0.0;
    for (int i = begin; i <= end; ++i) {
      const Customer& customer = data_.customers[order[i]];
      weight += customer.weight;
    }
    double route_distance = distance_of(data_, data_.customers[order[begin]].start, data_.customers[order[begin]].end);
    for (int i = begin + 1; i <= end; ++i)
      route_distance += distance_of(data_, data_.customers[order[i - 1]].end, data_.customers[order[i]].end);
    pair<double, int> best{INF, -1};
    for (int v = 0; v < static_cast<int>(data_.vehicles.size()); ++v) {
      const Vehicle& vehicle = data_.vehicles[v];
      if (weight > vehicle.capacity + EPS) continue;
      if (!mshprp_packing::bridge.evaluate(data_, vector<int>(order.begin()+begin,order.begin()+end+1), v)) continue;
      const double cost = vehicle.distance_cost * route_distance + 500.0 * (end - begin);
      if (cost < best.first) best = {cost, v};
    }
    // Keep long equal-time runs bounded. Eviction changes only memo hits;
    // route_choice deterministically recomputes the same exact entry.
    if (route_cache_.size() >= PSI_ROUTE_CACHE_CAP) route_cache_.clear();
    route_cache_[key] = best;
    return best;
  }

  // The paper calls this a cost-network Dijkstra decoder. The graph is a DAG
  // indexed by sequence positions, so label-setting DP is the same shortest path.
  Decoded decode(const vector<int>& order) { eq::checkpoint();
    if (order.empty()) return {};
    const int n = static_cast<int>(order.size());
    vector<double> label(n + 1, INF);
    vector<int> predecessor(n + 1, -1), vehicle(n + 1, -1);
    label[0] = 0.0;
    for (int begin = 0; begin < n; ++begin) {
      if (!isfinite(label[begin])) continue;
      for (int end = begin; end < min(n, begin + 4); ++end) {
        const auto [cost, type] = route_choice(order, begin, end);
        if (!isfinite(cost) || label[begin] + cost >= label[end + 1]) continue;
        label[end + 1] = label[begin] + cost;
        predecessor[end + 1] = begin;
        vehicle[end + 1] = type;
      }
    }
    Decoded answer;
    answer.cost = label[n];
    if (!isfinite(answer.cost)) return answer;
    for (int end = n; end > 0; end = predecessor[end]) {
      const int begin = predecessor[end];
      Route route;
      route.vehicle = vehicle[end];
      route.customers.assign(order.begin() + begin, order.begin() + end);
      route.cost = route_choice(order, begin, end - 1).first;
      answer.routes.push_back(move(route));
    }
    reverse(answer.routes.begin(), answer.routes.end());
    if(eq::enabled && answer.cost<eq::best-1e-8){vector<eq::Route>rs;for(auto const&r:answer.routes)rs.push_back(eq::route(r.customers,r.vehicle));eq::publish(rs,answer.cost,data_.customers.size());}
    return answer;
  }

  // Exact shortest-path labels for the current permutation. A 2-opt reversal
  // changes only [left,right], so these labels remain valid outside that span.
  void prepare_reversal_labels(const vector<int>& order,
                               vector<double>& prefix, vector<double>& suffix) {
    const int n = static_cast<int>(order.size());
    prefix.assign(n + 1, INF);
    suffix.assign(n + 1, INF);
    prefix[0] = 0.0;
    suffix[n] = 0.0;
    for (int begin = 0; begin < n; ++begin) {
      if (!isfinite(prefix[begin])) continue;
      for (int end = begin; end < min(n, begin + 4); ++end) {
        const double cost = route_choice(order, begin, end).first;
        if (isfinite(cost)) prefix[end + 1] = min(prefix[end + 1], prefix[begin] + cost);
      }
    }
    for (int begin = n - 1; begin >= 0; --begin)
      for (int end = begin; end < min(n, begin + 4); ++end) {
        const double cost = route_choice(order, begin, end).first;
        if (isfinite(cost) && isfinite(suffix[end + 1]))
          suffix[begin] = min(suffix[begin], cost + suffix[end + 1]);
      }
  }

  double reversal_cost(const vector<int>& candidate, int left, int right,
                       const vector<double>& prefix, const vector<double>& suffix,
                       vector<double>& scratch) {
    const int n = static_cast<int>(candidate.size());
    const int stop = min(n, right + 4);
    fill(scratch.begin() + left + 1, scratch.begin() + stop + 1, INF);
    for (int begin = max(0, left - 3); begin <= right; ++begin) {
      const double base = begin <= left ? prefix[begin] : scratch[begin];
      if (!isfinite(base)) continue;
      for (int end = begin; end < min(n, begin + 4); ++end) {
        if (end + 1 <= left || end + 1 > stop) continue;
        const double cost = route_choice(candidate, begin, end).first;
        if (isfinite(cost)) scratch[end + 1] = min(scratch[end + 1], base + cost);
      }
    }
    double result = INF;
    for (int split = right + 1; split <= stop; ++split)
      if (isfinite(scratch[split]) && isfinite(suffix[split]))
        result = min(result, scratch[split] + suffix[split]);
    return result;
  }

  void two_opt(vector<int>& order) {
    if (order.size() < 4) return;
    double best = decode(order).cost;
    const int n = static_cast<int>(order.size());
    vector<double> prefix, suffix, scratch(n + 1, INF);
    prepare_reversal_labels(order, prefix, suffix);
    // Complete Algorithm 2 neighborhood. Acceptance uses the project's actual
    // decoded objective because routing mileage alone omits vehicle-dependent
    // cost, open-route splitting, consolidation charges, and 2D feasibility.
    for (int i = 0; i < n - 1; ++i) {
      for (int j = i + 1; j < n; ++j) {
        vector<int> candidate = order;
        reverse(candidate.begin() + i, candidate.begin() + j + 1);
        const double estimated = reversal_cost(candidate, i, j, prefix, suffix, scratch);
        // Confirm possible improvements with the unchanged full decoder. This
        // preserves acceptance, route witnesses, and incumbent event order.
        if (estimated + EPS < best || abs(estimated - best) <= 1e-5) {
          const double value = decode(candidate).cost;
          if (value + EPS < best) {
            order.swap(candidate);
            best = value;
            prepare_reversal_labels(order, prefix, suffix);
          }
        }
      }
    }
  }

  void mutate(vector<int>& particle, int length) {
    if (particle.size() < 2) return;
    const int selected_count = min(length, static_cast<int>(particle.size()));
    vector<int> selected(particle.size());
    iota(selected.begin(), selected.end(), 0);
    shuffle(selected.begin(), selected.end(), rng_);
    selected.resize(selected_count);
    vector<int> values;
    values.reserve(selected_count);
    for (int position : selected) values.push_back(particle[position]);
    for (int i = 0; i + 1 < selected_count; ++i) particle[selected[i]] = values[i + 1];
    particle[selected.back()] = values.front();
  }

  vector<int> crossover(const vector<int>& current, const vector<int>& guide, int length) {
    const int n = static_cast<int>(current.size());
    if (n < 2) return current;
    const int segment_length = min(length, n - 1);
    uniform_int_distribution<int> position(0, n - 1);
    const int anchor_position = position(rng_);
    const int anchor = current[anchor_position];
    const int guide_anchor = static_cast<int>(find(guide.begin(), guide.end(), anchor) - guide.begin());
    vector<int> segment;
    segment.reserve(segment_length);
    // The paper does not specify the end-of-particle boundary case. Circular
    // continuation preserves the published length p without including depot.
    for (int step = 1; step <= segment_length; ++step) segment.push_back(guide[(guide_anchor + step) % n]);
    vector<char> in_segment(n, 0);
    for (int value : segment) in_segment[value] = 1;
    vector<int> child;
    child.reserve(n);
    for (int value : current) {
      if (value == anchor) child.insert(child.end(), segment.begin(), segment.end());
      if (!in_segment[value]) child.push_back(value);
    }
    return child;
  }
};

int native_main(int argc, char** argv) {
  if (argc < 3) {
    cerr << "usage: hybrid_psi orders.csv distance.csv [seed] [population=100] [iterations=100]\n";
    return 2;
  }
  Data data;
  if (!load(argv[1], argv[2], data)) {
    cerr << "load failed\n";
    return 3;
  }
  const int seed = argc > 3 ? atoi(argv[3]) : 42;
  const int population = argc > 4 ? atoi(argv[4]) : 100;
  const int iterations = argc > 5 ? atoi(argv[5]) : 100;
  mshprp_packing::bridge.initialize(argv[1],argv[2]);
  HybridPSI solver(data, seed);
#ifdef PSI_REVERSE_TEST
  if (std::getenv("PSI_REVERSE_TEST")) {
    vector<int> order(data.customers.size());
    iota(order.begin(), order.end(), 0);
    mt19937 test_rng(seed);
    shuffle(order.begin(), order.end(), test_rng);
    solver.audit_reversal_costs(move(order));
    return 0;
  }
#endif
  const Decoded answer = solver.solve(max(2, population), max(1, iterations));
  vector<int> seen(data.customers.size(), 0);
  bool route_limit = !answer.routes.empty(), packing = !answer.routes.empty();
  double audited_cost = 0.0;
  for (int route_index = 0; route_index < static_cast<int>(answer.routes.size()); ++route_index) {
    const Route& route = answer.routes[route_index];
    route_limit = route_limit && route.customers.size() <= 4;
    audited_cost += route.cost;
    double weight = 0.0;
    vector<Item> items;
    cout << "route=" << route_index + 1 << " vehicle=" << data.vehicles[route.vehicle].type << " fragments=";
    for (int i = 0; i < static_cast<int>(route.customers.size()); ++i) {
      const int customer_index = route.customers[i];
      const Customer& customer = data.customers[customer_index];
      if (i) cout << ',';
      cout << customer.id << '#' << customer_index;
      ++seen[customer_index];
      weight += customer.weight;
      items.insert(items.end(), customer.items.begin(), customer.items.end());
    }
    const Vehicle& vehicle = data.vehicles[route.vehicle];
    packing = packing && weight <= vehicle.capacity + EPS && mshprp_packing::bridge.evaluate(data, route.customers, route.vehicle);
    cout << " route_cost=" << fixed << setprecision(2) << route.cost << '\n';
  }
  const bool coverage = all_of(seen.begin(), seen.end(), [](int count) { return count == 1; });
  cout << fixed << setprecision(2) << "customers=" << data.customers.size() << " cost=" << answer.cost
       << " routes=" << answer.routes.size() << " population=" << population << " iterations=" << iterations << '\n';
  const bool cost_ok = abs(audited_cost - answer.cost) <= 1e-5 * max(1.0, abs(answer.cost));
  cout << "audit_coverage=" << coverage << " audit_route_limit=" << route_limit << " audit_packing=" << packing
       << " audit_cost=" << cost_ok << '\n';
  return isfinite(answer.cost) && coverage && route_limit && packing && cost_ok ? 0 : 4;

return 0;
}

int main(int argc,char** argv){
  try {int code=native_main(argc,argv);
    eq::emit(std::string("{\"event\":\"stop\",\"reason\":\"")+(eq::expired()?"deadline":code?"error":"native_stop")+"\"}");return eq::expired()?0:code;
  }catch(eq::Deadline const&){return 0;}
}
