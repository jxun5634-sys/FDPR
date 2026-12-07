#pragma once
#include "legacy_industrial.hpp"
#include "mshprp_packing_adapter.hpp"
#include "open_path_table.hpp"
#include <array>
#include <chrono>
#include <set>
#include <queue>
#include <stdexcept>

namespace modern {
using Clock = std::chrono::steady_clock;
struct Column {
    std::vector<int> orders;
    int vehicle = -1;
    double cost = INF;
};
struct Solution {
    std::vector<Column> routes;
    double cost = INF;
};
inline std::string key(const std::vector<int>& orders, int vehicle = -1) {
    std::string out = std::to_string(vehicle) + ":";
    for (int i : orders) out += std::to_string(i) + ",";
    return out;
}
inline std::string set_key(std::vector<int> orders) { std::sort(orders.begin(), orders.end()); return key(orders); }
inline double open_distance(const Data& data, const std::vector<int>& orders) {
    if (orders.empty()) return 0;
    double dist = distance_of(data, data.customers[orders.front()].start, data.customers[orders.front()].end);
    for (size_t i = 1; i < orders.size(); ++i)
        dist += distance_of(data, data.customers[orders[i - 1]].end, data.customers[orders[i]].end);
    return dist;
}

// Evaluates an explicit sequence. It never changes assignments or visit order.
class RouteEvaluator {
    const Data& data_;
    const OpenPathTable* table_;
    std::unordered_map<std::string, double> cache_;
public:
    long long requests = 0, packing_calls = 0, cache_hits = 0;
    explicit RouteEvaluator(const Data& data, bool allow_table=true) : data_(data), table_(allow_table?active_route_table:nullptr) {
        if(table_ && table_->dataset()!=&data)throw std::runtime_error("route table/data identity mismatch");
    }
    std::vector<int> visit_order(const std::vector<int>& orders)const {return table_?table_->visit_order(orders):orders;}
    const Data& data() const { return data_; }
    double operator()(const std::vector<int>& orders, int vehicle) {
        ++requests;
        if (orders.empty() || orders.size() > 4 || vehicle < 0 || vehicle >= (int)data_.vehicles.size()) return INF;
        std::set<int> valid;
        for(int i:orders)if(i<0||i>=int(data_.customers.size())||!valid.insert(i).second)return INF;
        auto k = key(visit_order(orders), vehicle);
        auto found = cache_.find(k);
        if (found != cache_.end()) { ++cache_hits; return found->second; }
        std::set<int> unique;
        std::vector<Item> items;
        double weight = 0, area = 0;
        const auto& v = data_.vehicles[vehicle];
        for (int i : orders) {
            if (i < 0 || i >= (int)data_.customers.size() || !unique.insert(i).second) return cache_[k] = INF;
            const auto& order = data_.customers[i];
            weight += order.weight;
            for (const auto& item : order.items) { items.push_back(item); area += item.l * item.w; }
        }
        if (weight > v.capacity + EPS) return cache_[k] = INF;
        ++packing_calls;
        if (!mshprp_packing::bridge.evaluate(data_, orders, vehicle)) return cache_[k] = INF; // recognition failure, not exact infeasibility
        return cache_[k] = v.distance_cost * (table_?table_->distance(orders):open_distance(data_, orders)) + 500.0 * (orders.size() - 1);
    }
    Column best(const std::vector<int>& orders) {
        Column result{orders};
        for (int v = 0; v < (int)data_.vehicles.size(); ++v) {
            double c = (*this)(orders, v);
            if (c < result.cost) result = {visit_order(orders), v, c};
        }
        return result;
    }
};

class Pool {
    std::unordered_map<std::string, size_t> index_;
public:
    std::vector<Column> columns;
    void add(const Column& column) {
        if (!std::isfinite(column.cost)) return;
        auto k = key(column.orders, column.vehicle);
        auto [it, inserted] = index_.emplace(k, columns.size());
        if (inserted) columns.push_back(column);
        else if (column.cost < columns[it->second].cost) columns[it->second] = column;
    }
};

struct SplitResult { Solution solution; std::vector<Column> arcs; };
inline SplitResult split(const std::vector<int>& permutation, RouteEvaluator& eval, Pool* pool = nullptr) {
    int n = (int)permutation.size();
    std::vector<double> label(n + 1, INF);
    std::vector<Column> prev(n + 1);
    std::vector<int> from(n + 1, -1);
    std::vector<std::vector<Column>> adjacency(n + 1);
    SplitResult result;
    label[0] = 0;
    for (int i = 0; i < n; ++i) {
        std::vector<int> route;
        // A packing failure is NOT a valid stopping condition for subsequent segments.
        for (int j = i; j < std::min(n, i + 4); ++j) {
            route.push_back(permutation[j]);
            for (int v = 0; v < (int)eval.data().vehicles.size(); ++v) {
                double cost = eval(route, v);
                if (!std::isfinite(cost)) continue;
                Column column{eval.visit_order(route), v, cost};
                result.arcs.push_back(column);
                if (pool) pool->add(column); // all evaluated feasible arcs, even for rejected permutations
                adjacency[i].push_back(column);
            }
        }
    }
    // Paper section 3.2.1 explicitly uses SPFA on the auxiliary multigraph.
    std::queue<int> queue; queue.push(0);
    std::vector<bool> queued(n + 1, false); queued[0] = true;
    while (!queue.empty()) {
        int i = queue.front(); queue.pop(); queued[i] = false;
        for (const auto& column : adjacency[i]) {
            int j = i + int(column.orders.size());
            if (label[i] + column.cost < label[j]) {
                label[j] = label[i] + column.cost; from[j] = i; prev[j] = column;
                if (!queued[j]) { queue.push(j); queued[j] = true; }
            }
        }
    }
    result.solution.cost = label[n];
    if (!std::isfinite(label[n])) return result;
    for (int j = n; j > 0; j = from[j]) {
        if (from[j] < 0) throw std::runtime_error("broken Split predecessor");
        result.solution.routes.push_back(prev[j]);
    }
    std::reverse(result.solution.routes.begin(), result.solution.routes.end());
    if(eq::enabled && eq::observer){std::vector<eq::Route>rs;for(auto const&r:result.solution.routes)rs.push_back(eq::route(r.orders,r.vehicle));eq::observer(rs,result.solution.cost);}
    return result;
}

inline std::vector<int> nearest_neighbor(const Data& data) {
    std::vector<int> order;
    std::vector<bool> used(data.customers.size());
    std::string city = data.customers.front().start;
    while (order.size() < used.size()) {
        int best = -1; double dist = INF;
        for (int i = 0; i < (int)used.size(); ++i) {
            if (used[i]) continue;
            double d = distance_of(data, city, data.customers[i].end);
            if (d < dist) { dist = d; best = i; }
        }
        if (best < 0) throw std::runtime_error("missing distance in nearest neighbor");
        used[best] = true;
        order.push_back(best);
        city = data.customers[best].end;
    }
    return order;
}

// Replays coverage, weight, recognized loading feasibility and full open cost with a fresh evaluator.
inline bool validate(const Data& data, const Solution& solution, std::string* error = nullptr) {
    auto fail = [&](const char* reason) { if (error) *error = reason; return false; };
    std::vector<int> cover(data.customers.size(), 0);
    RouteEvaluator fresh(data, false);
    double cost = 0;
    for (const auto& route : solution.routes) {
        for (int i : route.orders) {
            if (i < 0 || i >= (int)cover.size()) return fail("invalid order index");
            ++cover[i];
        }
        double c = fresh(route.orders, route.vehicle);
        if (!std::isfinite(c)) return fail("unrecognized loading / capacity / cardinality");
        if (std::abs(c - route.cost) > 1e-6 * std::max(1.0, std::abs(c))) return fail("route cost mismatch");
        cost += c;
    }
    for (int count : cover) if (count != 1) return fail("not exact order cover");
    if (!std::isfinite(solution.cost) || std::abs(cost - solution.cost) > 1e-6 * std::max(1.0, std::abs(cost))) return fail("solution cost mismatch");
    return true;
}
} // namespace modern
