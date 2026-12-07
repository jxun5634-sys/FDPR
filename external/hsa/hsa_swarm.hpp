#pragma once
// Zhang et al. (2018), Fig. 2 and Sections 3.3, 3.7, 3.8.
// Algorithm-only component. It cannot evaluate routes or pack rectangles.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace hsa {
struct Evaluation {
    double cost = 0, area_violation = 0, capacity_violation = 0;
    // Coverage, route cardinality and geometric witness are checked upstream.
    bool feasible = false;
};
struct Penalties {
    double area, capacity;
    Penalties(double a, double b) : area(a), capacity(b) {
        if (!std::isfinite(a) || !std::isfinite(b) || a < .001 || a > 1000 ||
            b < .001 || b > 1000) throw std::invalid_argument("invalid initial HSA penalties");
    }
    double fitness(const Evaluation& e) const {
        return e.cost + area * e.area_violation + capacity * e.capacity_violation;
    }
    void adapt(std::size_t bad_area, std::size_t bad_capacity, std::size_t count) {
        area = std::clamp(bad_area > count / 2 ? area * 1.001 : area / 1.001, .001, 1000.);
        capacity = std::clamp(bad_capacity > count / 2 ? capacity * 1.001 : capacity / 1.001, .001, 1000.);
    }
};
struct SwarmParameters {
    std::size_t population = 20, onlookers = 20, introduced = 6;
    std::uint64_t limit, iterations;
    double similarity_threshold = .8;
    explicit SwarmParameters(std::uint64_t customers)
        : limit(50 * customers), iterations(2000 * customers) {
        if (!customers || customers > std::numeric_limits<std::uint64_t>::max()/2000)
            throw std::invalid_argument("invalid customer count");
    }
};
template<class Solution> struct FoodSource {
    Solution solution;
    Evaluation evaluation;
    std::uint64_t trial = 0;
};
template<class Solution> struct SwarmResult {
    std::optional<FoodSource<Solution>> best_feasible;
    std::vector<FoodSource<Solution>> population;
    std::uint64_t completed_iterations = 0;
    bool interrupted = false;
};
template<class Solution> struct SwarmOperations {
    // nullopt indicates interrupted/incomplete work, never an infeasible solution.
    std::function<std::optional<Solution>()> feasible_initial, random_solution;
    std::function<std::optional<Solution>(const Solution&)> neighbor;
    std::function<std::optional<Evaluation>(const Solution&)> evaluate;
    std::function<double(const Solution&, const Solution&)> similarity;
    std::function<bool()> stop;
    std::function<void(const FoodSource<Solution>&)> incumbent;
    std::function<void(const Penalties&)> penalty_changed;
    // Observability only: the callback must not modify the search state or RNG.
    std::function<void(std::uint64_t completed_iterations, std::size_t initialized_sources)> progress;
    std::function<void(std::uint64_t completed_iterations,
                       const std::vector<FoodSource<Solution>>&, const Penalties&)> diagnostics;
};

template<class Solution>
inline void compress_population(std::vector<FoodSource<Solution>>& population,
    const SwarmParameters& p, const Penalties& penalties,
    const std::function<double(const Solution&, const Solution&)>& similarity) {
    std::stable_sort(population.begin(), population.end(), [&](const auto& a, const auto& b) {
        return penalties.fitness(a.evaluation) < penalties.fitness(b.evaluation);
    });
    // The paper does not specify the pair traversal or which duplicate to keep.
    // Disclosed deterministic completion: inspect in fitness order, retain better.
    for (std::size_t i = 0; i < population.size() && population.size() > p.population; ++i) {
        std::size_t j = i + 1;
        while (j < population.size() && population.size() > p.population) {
            if (similarity(population[i].solution, population[j].solution) > p.similarity_threshold)
                population.erase(population.begin() + j);
            else ++j;
        }
    }
    // Section 3.8.1 stops at P; it does not remove all duplicates then refill.
    if (population.size() > p.population)
        population.erase(population.begin() + p.population, population.end());
}

template<class Solution>
SwarmResult<Solution> run_swarm(const SwarmParameters& p, Penalties penalties,
    const SwarmOperations<Solution>& op, std::mt19937& rng) {
    if (!p.population || !p.limit || !op.feasible_initial || !op.random_solution ||
        !op.neighbor || !op.evaluate || !op.similarity || !op.stop)
        throw std::invalid_argument("incomplete HSA swarm configuration");
    SwarmResult<Solution> result;
    if (op.penalty_changed) op.penalty_changed(penalties);
    auto& population = result.population;
    auto stopped = [&] { if (op.stop()) result.interrupted = true; return result.interrupted; };
    auto assess = [&](std::optional<Solution> solution) -> std::optional<FoodSource<Solution>> {
        if (!solution || stopped()) { result.interrupted = true; return std::nullopt; }
        auto evaluation = op.evaluate(*solution);
        if (!evaluation || stopped()) { result.interrupted = true; return std::nullopt; }
        const auto& e = *evaluation;
        if (!std::isfinite(e.cost) || e.cost < 0 || !std::isfinite(e.area_violation) ||
            e.area_violation < 0 || !std::isfinite(e.capacity_violation) || e.capacity_violation < 0 ||
            (e.feasible && (e.area_violation != 0 || e.capacity_violation != 0)))
            throw std::runtime_error("invalid HSA evaluation");
        FoodSource<Solution> source{std::move(*solution), e, 0};
        // Save every feasible candidate, even if penalties reject it from swarm.
        if (e.feasible && (!result.best_feasible || e.cost < result.best_feasible->evaluation.cost)) {
            result.best_feasible = source;
            if (op.incumbent) op.incumbent(source);
        }
        return source;
    };
    auto better = [&](const auto& a, const auto& b) {
        // Recompute with CURRENT penalties; never cache stale fitness values.
        return penalties.fitness(a.evaluation) < penalties.fitness(b.evaluation);
    };
    auto accept = [&](auto& old, auto&& candidate) {
        if (better(candidate, old)) old = std::move(candidate);
        else ++old.trial;
    };
    for (std::size_t i = 0; i < p.population; ++i) {
        if (stopped()) return result;
        auto source = assess(op.feasible_initial());
        if (!source) return result;
        if (!source->evaluation.feasible) throw std::runtime_error("HSA initial population must be feasible");
        population.push_back(std::move(*source));
        if (op.progress) op.progress(0, population.size());
    }
    if (op.diagnostics) op.diagnostics(0, population, penalties);
    for (std::uint64_t iteration = 0; iteration < p.iterations; ++iteration) {
        if (stopped()) break;
        std::size_t bad_area = 0, bad_capacity = 0;
        for (const auto& source : population) {
            bad_area += source.evaluation.area_violation > 0;
            bad_capacity += source.evaluation.capacity_violation > 0;
        }
        // Update once at iteration start; placement is not specified in Fig. 2.
        penalties.adapt(bad_area, bad_capacity, population.size());
        if (op.penalty_changed) op.penalty_changed(penalties);
        for (auto& source : population) {
            if (stopped()) return result;
            auto candidate = assess(op.neighbor(source.solution));
            if (!candidate) return result;
            accept(source, std::move(*candidate));
        }
        // Fig. 2: collect Gi against unchanged post-employed sources, THEN commit.
        std::vector<std::optional<FoodSource<Solution>>> groups(population.size());
        std::vector<double> weights;
        for (const auto& source : population)
            weights.push_back(1. / std::max(1e-12, penalties.fitness(source.evaluation)));
        std::discrete_distribution<std::size_t> roulette(weights.begin(), weights.end());
        for (std::size_t k = 0; k < p.onlookers; ++k) {
            if (stopped()) return result;
            std::size_t i = roulette(rng);
            auto candidate = assess(op.neighbor(population[i].solution));
            if (!candidate) return result;
            if (!groups[i] || better(*candidate, *groups[i])) groups[i] = std::move(candidate);
        }
        for (std::size_t i = 0; i < population.size(); ++i)
            if (groups[i]) accept(population[i], std::move(*groups[i]));
        for (auto& source : population) {
            // >= avoids skipping a threshold crossed by both stages in one cycle.
            if (source.trial >= p.limit) {
                if (stopped()) return result;
                auto fresh = assess(op.random_solution());
                if (!fresh) return result;
                source = std::move(*fresh);
            }
        }
        for (std::size_t i = 0; i < p.introduced; ++i) {
            if (stopped()) return result;
            auto fresh = assess(op.random_solution());
            if (!fresh) return result;
            population.push_back(std::move(*fresh));
        }
        compress_population(population, p, penalties, op.similarity);
        ++result.completed_iterations;
        if (op.progress) op.progress(result.completed_iterations, p.population);
        if (op.diagnostics) op.diagnostics(result.completed_iterations, population, penalties);
    }
    return result;
}
} // namespace hsa
