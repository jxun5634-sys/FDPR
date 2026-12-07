#pragma once
#include "route_core.hpp"
#include "rojas_split.hpp"

namespace modern {
struct RojasState { std::vector<int> permutation; SplitResult decoded; };
struct RojasStats {
    int iterations = 0, accepted = 0;
    std::array<int, 4> levels{};
    long long random_insertions = 0, restricted_insertions = 0;
    int n_insertions = 0;
    bool finished_four_levels = false;
    long long local_accepted = 0, split_calls = 0;
    long long graph_rows_rebuilt = 0, graph_rows_reused = 0;
    std::vector<double> incumbent_costs;
    std::vector<int> level_trace;
};
inline std::vector<int> rojas_shake(std::vector<int> order, int level, std::mt19937& rng) {
    const int n = int(order.size());
    if (level < 1 || level > 4) throw std::runtime_error("Rojas four-level interpretation required");
    if (n < 2) return order;
    std::vector<int> indices(n); std::iota(indices.begin(), indices.end(), 0);
    std::shuffle(indices.begin(), indices.end(), rng);
    if (level == 1) {
        int a = indices[0], b = indices[1]; if (a > b) std::swap(a, b);
        std::reverse(order.begin() + a, order.begin() + b + 1);
    } else if (level == 2) {
        if (n < 3) return order; // empty 3-opt neighbourhood, explicitly disclosed
        std::vector<int> cuts(n + 1); std::iota(cuts.begin(), cuts.end(), 0);
        std::shuffle(cuts.begin(), cuts.end(), rng); cuts.resize(3); std::sort(cuts.begin(), cuts.end());
        int a = cuts[0], b = cuts[1], c = cuts[2];
        std::vector<int> left(order.begin()+a, order.begin()+b), right(order.begin()+b, order.begin()+c);
        // Seven nonidentity reconnections of two cut segments, with the exterior fixed.
        int pattern = std::uniform_int_distribution<int>(1,7)(rng);
        if (pattern & 1) std::reverse(left.begin(), left.end());
        if (pattern & 2) std::reverse(right.begin(), right.end());
        if (pattern & 4) std::swap(left, right);
        auto out = order.begin()+a;
        out = std::copy(left.begin(), left.end(), out); std::copy(right.begin(), right.end(), out);
    } else {
        if (n < level + 1) return order;
        // Section 4.5: k exchanges over k+1 nodes. Algorithm 6 labels
        // these levels "4-Swap" and "5-Swap" (node-count naming).
        for (int j = 1; j <= level; ++j) std::swap(order[indices[0]], order[indices[j]]);
    }
    return order;
}
inline std::vector<int> rojas_insert(std::vector<int> order, int customer, int position) {
    auto at = std::find(order.begin(), order.end(), customer);
    if (at == order.end() || position < 0 || position >= int(order.size())) throw std::runtime_error("invalid insertion");
    order.erase(at); order.insert(order.begin() + position, customer); return order;
}

// Decoder injection keeps the accepted-state regression test independent of packing.
// i,j are CURRENT tour positions, zero-based here; Algorithm 6 uses one-based indices.
template<class Decode>
inline RojasState rojas_vnd(RojasState work, int n_insertions, std::mt19937& rng,
                           RojasStats& stats, Decode&& decode) {
    const int n = int(work.permutation.size());
    if (n_insertions < 0 || n_insertions > n) throw std::runtime_error("invalid Rojas insertion count");
    if (n == 0) return work;
    auto try_insert = [&](int source, int target) {
        auto candidate_order = rojas_insert(work.permutation, work.permutation[source], target);
        auto candidate = decode(candidate_order); ++stats.split_calls;
        if (candidate.solution.cost < work.decoded.solution.cost) {
            work = {std::move(candidate_order), std::move(candidate)};
            ++stats.local_accepted;
            return true;
        }
        return false;
    };
    for (int i = 0; i < n; ++i) {
        ++stats.random_insertions;
        bool improved = try_insert(i, std::uniform_int_distribution<int>(0, n - 1)(rng));
        if (!improved) {
            for (int j = 0; j < n_insertions; ++j) {
                ++stats.restricted_insertions;
                // Algorithm 8 moves customer at j into position i.
                // User approved updating work immediately after strict improvement.
                try_insert(j, i);
            }
        }
    }
    return work;
}

inline Solution solve_rojas_from_tour(RouteEvaluator& eval, const std::vector<int>& initial,
                                      unsigned seed, RojasStats& stats) {
    std::vector<int> sorted = initial;
    std::sort(sorted.begin(), sorted.end());
    if (sorted.size() != eval.data().customers.size() || sorted.empty())
        throw std::runtime_error("invalid Rojas initial tour size");
    for (int i = 0; i < int(sorted.size()); ++i)
        if (sorted[i] != i) throw std::runtime_error("invalid Rojas initial tour coverage");
    std::mt19937 rng(seed);
    RojasIncrementalSplit incremental(eval);
    auto decode = [&](const std::vector<int>& order) {
        eq::checkpoint();auto result=incremental(order);eq::observe_modern(result.solution,eval.data().customers.size());
        stats.graph_rows_rebuilt=incremental.rebuilt_rows;
        stats.graph_rows_reused=incremental.reused_rows;
        return result;
    };
    RojasState incumbent{initial, decode(initial)}; ++stats.split_calls;
    if (!std::isfinite(incumbent.decoded.solution.cost)) throw std::runtime_error("Rojas initial Split failed");
    stats.n_insertions = int(initial.size()) / 2; // floor convention, disclosed for odd n
    stats.incumbent_costs.push_back(incumbent.decoded.solution.cost);
    int k = 1;
    // User-confirmed correction to Algorithm 6's `until k=kmax`:
    // execute all four levels; reset on improvement; finish only after level 4 fails.
    while (k <= 4) {
        ++stats.iterations; ++stats.levels[k-1]; stats.level_trace.push_back(k);
        auto permutation = rojas_shake(incumbent.permutation, k, rng);
        RojasState work{permutation, decode(permutation)}; ++stats.split_calls;
        work = rojas_vnd(std::move(work), stats.n_insertions, rng, stats, decode);
        if (work.decoded.solution.cost < incumbent.decoded.solution.cost) {
            incumbent = std::move(work); ++stats.accepted; k = 1;
            stats.incumbent_costs.push_back(incumbent.decoded.solution.cost);
        } else ++k;
    }
    stats.finished_four_levels = true;
    return incumbent.decoded.solution;
}
} // namespace modern
