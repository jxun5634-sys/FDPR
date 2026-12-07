#pragma once
#include "route_core.hpp"
#include "cbc_model.hpp"
#include "route_refiner_ilp.hpp"

namespace modern {
struct RomeroOptions {
    // Mandatory independent Algorithm 2 parameter: no calibrated value is
    // established in the available paper. Never silently invent a default.
    int ls_moves = -1;
    double pool_percentile = -1;
    int partition_capacity = -1;
    int partition_ls_moves = -1;
    unsigned seed = 42;
};
inline int paper_ils_iterations(size_t n) {
    if (n == 0 || n > size_t(std::numeric_limits<int>::max() / 50))
        throw std::runtime_error("unsupported order count for paper 50*n iterations");
    return int(n) * 50; // Romero section 4.1: main-loop limit, not a wall-clock limit.
}
inline int paper_perturb_depth(size_t n) {
    if (!n) throw std::runtime_error("empty problem");
    // Section 4.1 gives 0.15*n, but not integer rounding. Floor plus a one-node
    // lower bound is an explicit implementation convention, NOT a paper claim.
    return int(std::max(size_t(1), n * 3 / 20));
}
struct RomeroStats {
    int ils_iterations = 0, accepted = 0, perturbations = 0;
    long long ls_evaluations = 0, ls_calls = 0, ls_degenerate_calls = 0;
    long long refine_evaluations = 0;
    long long refine_mip_solves = 0;
    int partition_iterations = 0;
    long long partition_ls_evaluations = 0;
    std::vector<int> subproblem_sizes;
    std::vector<unsigned> subproblem_seeds;
    std::vector<std::vector<int>> subproblem_orders;
    int ils_limit = 0, perturb_depth = 0;
    bool main_loop_completed = false, sp_optimal = false, refiner_completed = false;
    size_t raw_columns = 0, reduced_columns = 0;
    std::array<size_t, 4> columns_by_vehicle{};
    int mip_status = 0;
    bool mip_primal_valid = false;
    double before_sp = INF, after_sp = INF, after_refine = INF;
    double search_seconds = 0, mip_seconds = 0, refine_seconds = 0;
};
struct SearchState { std::vector<int> permutation; SplitResult decoded; };

inline void random_2opt(SearchState& state, RouteEvaluator& eval, std::mt19937& rng,
                        int moves, RomeroStats& stats) {
    if (moves < 0) throw std::runtime_error("Algorithm 2 iteration parameter must be explicitly supplied");
    ++stats.ls_calls;
    int n = (int)state.permutation.size();
    if (n < 2) { ++stats.ls_degenerate_calls; return; }
    std::uniform_int_distribution<int> pick(0, n - 1);
    for (int move = 0; move < moves; ++move) {
        int a = pick(rng), b = pick(rng);
        if (a == b) { --move; continue; }
        if (a > b) std::swap(a, b);
        auto candidate = state.permutation;
        std::reverse(candidate.begin() + a, candidate.begin() + b + 1);
        auto decoded = split(candidate, eval);
        ++stats.ls_evaluations;
        // Paper Algorithm 2: strict improvement; do not copy source's undocumented 1% gate.
        if (decoded.solution.cost < state.decoded.solution.cost)
            state = {std::move(candidate), std::move(decoded)};
    }
}

inline std::vector<int> perturb(std::vector<int> permutation, int depth, std::mt19937& rng) {
    std::vector<int> positions(permutation.size());
    std::iota(positions.begin(), positions.end(), 0);
    std::shuffle(positions.begin(), positions.end(), rng);
    positions.resize(std::min((int)positions.size(), depth));
    std::vector<int> values;
    for (int p : positions) values.push_back(permutation[p]);
    std::shuffle(values.begin(), values.end(), rng);
    for (size_t i = 0; i < positions.size(); ++i) permutation[positions[i]] = values[i];
    return permutation;
}

inline std::vector<Column> reduce_pool(const Pool& pool, const Data& data, double percentile,
                                      const std::vector<Column>& last_graph) {
    if (!std::isfinite(percentile) || percentile <= 0 || percentile > 1)
        throw std::runtime_error("explicit pool percentile must be in (0,1]");
    auto score = [&](const Column& c) {
        double weight = 0;
        for (int i : c.orders) weight += data.customers.at(i).weight;
        if (!(weight > 0)) throw std::runtime_error("nonpositive pool route weight");
        return c.cost / weight;
    };
    // Section 3.2.3 prose: calculate the threshold on the extracted pool before
    // applying redundancy and cost filters. Linear quantile interpolation is
    // disclosed as a convention; publisher Algorithm 3 visually verified.
    std::vector<double> scores;
    for (const auto& c : pool.columns) scores.push_back(score(c));
    std::sort(scores.begin(), scores.end());
    double threshold = INF;
    if (!scores.empty()) {
        double position = percentile * double(scores.size() - 1);
        size_t lo = size_t(std::floor(position)), hi = size_t(std::ceil(position));
        threshold = scores[lo] + (scores[hi] - scores[lo]) * (position - lo);
    }
    // Infinite fleet, fixed order cover and no other master resources: the cheapest
    // feasible route with the same order SET safely dominates other columns.
    std::map<std::string, Column> cheapest;
    for (const auto& c : pool.columns) {
        auto k = set_key(c.orders);
        auto it = cheapest.find(k);
        if (it == cheapest.end() || c.cost < it->second.cost) cheapest[k] = c;
    }
    Pool kept;
    for (const auto& [k, c] : cheapest) if (score(c) <= threshold) kept.add(c);
    // Preserve actual typed arcs from the final ILS graph. No extra incumbent
    // protection and no replacing these protected arcs by different columns.
    for (const auto& c : last_graph) kept.add(c);
    return kept.columns;
}

inline Solution solve_sp(const Data& data, const std::vector<Column>& columns,
                         RomeroStats& stats) {
    if (columns.empty()) throw std::runtime_error("empty SP pool");
    auto start_time = Clock::now();
    CbcModel model;
    std::vector<std::vector<int>> coverage(data.customers.size());
    for (const auto& c : columns) {
        int variable = model.binary(c.cost);
        for (int order : c.orders) coverage.at(order).push_back(variable);
    }
    for (const auto& indices : coverage) model.row(indices, std::vector<double>(indices.size(), 1), 'E', 1);
    // No extra warm-start or fallback outside the filtered paper pool.
    auto x = model.solve();
    stats.mip_status = model.status(); stats.sp_optimal = true;
    Solution result; result.cost = 0;
    for (size_t j = 0; j < columns.size(); ++j) if (x[j] > .5) {
        result.routes.push_back(columns[j]); result.cost += columns[j].cost;
    }
    stats.mip_primal_valid = validate(data, result);
    if (!stats.mip_primal_valid) throw std::runtime_error("invalid SP solution");
    if (std::abs(result.cost - model.objective()) > 1e-6 * std::max(1.0, std::abs(result.cost)))
        throw std::runtime_error("SP objective mismatch");
    stats.mip_seconds = std::chrono::duration<double>(Clock::now() - start_time).count();
    return result;
}

inline Solution solve_romero_subproblem(RouteEvaluator& eval, const RomeroOptions& options, RomeroStats& stats) {
    stats = {};
    const auto& data = eval.data();
    std::mt19937 rng(options.seed);
    Pool pool;
    auto begin = Clock::now();
    if (options.ls_moves < 0) throw std::runtime_error("missing Algorithm 2 iteration parameter (--ls)");
    stats.ils_limit = paper_ils_iterations(data.customers.size());
    stats.perturb_depth = paper_perturb_depth(data.customers.size());
    auto initial = nearest_neighbor(data);
    SearchState incumbent{initial, split(initial, eval)};
    if (!std::isfinite(incumbent.decoded.solution.cost)) throw std::runtime_error("Split lost singleton cover");
    random_2opt(incumbent, eval, rng, options.ls_moves, stats);
    // Publisher Algorithm 1 lines 2-3: only the graph returned by completed LS
    // enters the pool. Rejected inner LS candidates never enter it.
    for (const auto& arc : incumbent.decoded.arcs) pool.add(arc);
    auto last_graph = incumbent.decoded.arcs;
    for (int i = 0; i < stats.ils_limit; ++i) {
        ++stats.perturbations;
        auto candidate = perturb(incumbent.permutation, stats.perturb_depth, rng);
        SearchState trial{candidate, split(candidate, eval)};
        random_2opt(trial, eval, rng, options.ls_moves, stats);
        for (const auto& arc : trial.decoded.arcs) pool.add(arc);
        last_graph = trial.decoded.arcs; // last ILS iteration, even when its solution is rejected
        ++stats.ils_iterations;
        if (trial.decoded.solution.cost < incumbent.decoded.solution.cost) {
            incumbent = std::move(trial); ++stats.accepted;
        }
    }
    stats.main_loop_completed = true;
    stats.search_seconds = std::chrono::duration<double>(Clock::now() - begin).count();
    stats.raw_columns = pool.columns.size();
    for (const auto& c : pool.columns) if (c.vehicle < 4) ++stats.columns_by_vehicle[c.vehicle];
    stats.before_sp = incumbent.decoded.solution.cost;
    auto reduced = reduce_pool(pool, data, options.pool_percentile, last_graph);
    stats.reduced_columns = reduced.size();
    auto result = solve_sp(data, reduced, stats);
    stats.after_sp = result.cost;
    if(eq::observer){std::vector<eq::Route>rs;for(auto const&r:result.routes)rs.push_back(eq::route(r.orders,r.vehicle));eq::observer(rs,result.cost);}
    auto refine_start = Clock::now();
    // User selected the section 3.2 ILP interpretation, not enumeration/ILS.
    for (auto& route : result.routes)
        route = refine_route_ilp(route, eval, stats.refine_mip_solves, stats.refine_evaluations);
    stats.refiner_completed = true;
    result.cost = 0;
    for (const auto& route : result.routes) result.cost += route.cost;
    stats.after_refine = result.cost;
    stats.refine_seconds = std::chrono::duration<double>(Clock::now() - refine_start).count();
    return result;
}

struct PartitionState {
    std::vector<int> permutation;
    std::vector<std::vector<int>> groups;
    double cost = INF;
};
struct PartitionDistances {
    std::vector<double> start_to_end, end_to_start;
    std::vector<std::vector<double>> end_to_end;
    explicit PartitionDistances(const Data& data) {
        const int n = int(data.customers.size());
        start_to_end.resize(n);
        end_to_start.resize(n);
        end_to_end.assign(n, std::vector<double>(n));
        for (int i = 0; i < n; ++i) {
            start_to_end[i] = distance_of(data, data.customers[i].start, data.customers[i].end);
            end_to_start[i] = distance_of(data, data.customers[i].end, data.customers[i].start);
            for (int j = 0; j < n; ++j)
                end_to_end[i][j] = distance_of(data, data.customers[i].end, data.customers[j].end);
        }
    }
};
// Section 3.2 simplified CVRP: unit demand counts service requests, capacity is
// microservice capacity (NOT the four-order truck limit). Closed CVRP distance
// is the target-matrix adaptation of the partition objective.
inline PartitionState partition_split(const std::vector<int>& permutation, const PartitionDistances& distance, int capacity) {
    if (capacity < 1) throw std::runtime_error("partition capacity must be explicit and positive");
    int n = int(permutation.size());
    std::vector<double> label(n + 1, INF);
    std::vector<int> from(n + 1, -1);
    label[0] = 0;
    for (int i = 0; i < n; ++i) {
        double length = 0;
        for (int j = i; j < n && j - i < capacity; ++j) {
            const int current = permutation[j];
            length += j == i ? distance.start_to_end[current] :
                distance.end_to_end[permutation[j - 1]][current];
            double cost = length + distance.end_to_start[current];
            if (label[i] + cost < label[j + 1]) { label[j + 1] = label[i] + cost; from[j + 1] = i; }
        }
    }
    PartitionState result{permutation, {}, label[n]};
    for (int j = n; j > 0; j = from[j]) {
        if (from[j] < 0) throw std::runtime_error("partition lost request coverage");
        result.groups.emplace_back(permutation.begin() + from[j], permutation.begin() + j);
    }
    std::reverse(result.groups.begin(), result.groups.end());
    return result;
}

inline Solution solve_romero(RouteEvaluator& eval, const RomeroOptions& options, RomeroStats& stats) {
    // Required before any search. Missing settings never become invented defaults.
    if (options.ls_moves < 1 || options.partition_ls_moves < 1 || options.partition_capacity < 1 ||
        !std::isfinite(options.pool_percentile) || options.pool_percentile <= 0 || options.pool_percentile > 1)
        throw std::runtime_error("explicit LS, partition LS, partition capacity and percentile are required");
    stats = {};
    const auto& data = eval.data();
    std::mt19937 rng(options.seed);
    auto start = Clock::now();
    const PartitionDistances partition_distance(data);
    eq::set_phase("partition_ils");auto state = partition_split(nearest_neighbor(data), partition_distance, options.partition_capacity);
    auto local_search = [&](PartitionState& current) {
        int n = int(current.permutation.size());
        if (n < 2) return;
        std::uniform_int_distribution<int> pick(0, n - 1);
        for (int it = 0; it < options.partition_ls_moves; ++it) {
            int a = pick(rng), b = pick(rng);
            if (a == b) { --it; continue; }
            if (a > b) std::swap(a, b);
            auto candidate = current.permutation;
            std::reverse(candidate.begin() + a, candidate.begin() + b + 1);
            auto trial = partition_split(candidate, partition_distance, options.partition_capacity);
            ++stats.partition_ls_evaluations;
            if (trial.cost < current.cost) current = std::move(trial);
        }
    };
    local_search(state);
    stats.partition_iterations = paper_ils_iterations(data.customers.size());
    stats.perturb_depth = paper_perturb_depth(data.customers.size());
    for (int iteration = 0; iteration < stats.partition_iterations; ++iteration) {eq::checkpoint();
        auto permutation = perturb(state.permutation, stats.perturb_depth, rng);
        auto trial = partition_split(permutation, partition_distance, options.partition_capacity);
        local_search(trial);
        if (trial.cost < state.cost) state = std::move(trial);
    }
    stats.search_seconds = std::chrono::duration<double>(Clock::now() - start).count();
    stats.before_sp = stats.after_sp = stats.after_refine = 0;
    stats.main_loop_completed = stats.sp_optimal = stats.refiner_completed = true;
    Solution answer; answer.cost = 0;
    for (const auto& group : state.groups) {
        Data child = data; child.customers.clear();
        for (int order : group) child.customers.push_back(data.customers.at(order));
        RouteEvaluator child_eval(child);
        RomeroOptions child_options = options; child_options.seed = rng();
        RomeroStats sub;
        eq::set_phase("child_ils_sp_refiner");
        if(eq::enabled)eq::observer=[&](const std::vector<eq::Route>& child_routes,double cost){
            std::vector<eq::Route> rs;for(auto const&r:answer.routes)rs.push_back(eq::route(r.orders,r.vehicle));
            for(auto r:child_routes){for(int&i:r.orders)i=group.at(i);rs.push_back(r);}eq::publish(rs,answer.cost+cost,data.customers.size());
        };
        auto result = solve_romero_subproblem(child_eval, child_options, sub);
        if(eq::observer){std::vector<eq::Route>rs;for(auto const&r:result.routes)rs.push_back(eq::route(r.orders,r.vehicle));eq::observer(rs,result.cost);}
        eq::observer=nullptr;
        stats.subproblem_sizes.push_back(int(group.size()));
        stats.subproblem_orders.push_back(group);
        stats.subproblem_seeds.push_back(child_options.seed);
        stats.ils_iterations += sub.ils_iterations; stats.ils_limit += sub.ils_limit;
        stats.accepted += sub.accepted; stats.perturbations += sub.perturbations;
        stats.ls_evaluations += sub.ls_evaluations; stats.ls_calls += sub.ls_calls;
        stats.ls_degenerate_calls += sub.ls_degenerate_calls;
        stats.refine_evaluations += sub.refine_evaluations; stats.refine_mip_solves += sub.refine_mip_solves;
        stats.raw_columns += sub.raw_columns; stats.reduced_columns += sub.reduced_columns;
        for (int v = 0; v < 4; ++v) stats.columns_by_vehicle[v] += sub.columns_by_vehicle[v];
        stats.before_sp += sub.before_sp; stats.after_sp += sub.after_sp; stats.after_refine += sub.after_refine;
        stats.search_seconds += sub.search_seconds; stats.mip_seconds += sub.mip_seconds; stats.refine_seconds += sub.refine_seconds;
        stats.mip_status = sub.mip_status; stats.mip_primal_valid = sub.mip_primal_valid;
        eval.packing_calls += child_eval.packing_calls; eval.cache_hits += child_eval.cache_hits;
        for (auto route : result.routes) {
            for (int& order : route.orders) order = group.at(order);
            answer.cost += route.cost; answer.routes.push_back(std::move(route));
        }
    }
    if (!validate(data, answer)) throw std::runtime_error("partition recombination failed validation");
    return answer;
}
} // namespace modern
