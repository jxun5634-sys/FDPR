#pragma once
// HSA (Zhang et al. 2018) Figs. 6-7, independently transcribed in C++17.
// Fig. 5 delegates the actual item/space score to reference [12].
// The verified construction is in leung2011_construction.hpp.
// There is NO default score, SA-HLS fallback, or shared packing solver.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace hsa {
constexpr double eps = 1e-8;
struct Item { double length = 0, width = 0; int id = -1; };
struct Placement { int item = -1; double x = 0, y = 0, width = 0, length = 0; };
struct Layout {
    double height = std::numeric_limits<double>::infinity();
    std::vector<Placement> placements;
    bool complete = false;
};
struct PackingResult {
    Layout best;
    std::vector<int> sequence;
    bool interrupted = false;
    std::size_t constructions = 0, sa_trials = 0, sa_accepted = 0;
};
using Stop = std::function<bool()>;
using Construction = std::function<Layout(const std::vector<Item>&,
    const std::vector<int>&, double, bool, const Stop&)>;

// A witness checker, not a second packing algorithm. It never changes a layout.
inline bool verify_strip(const std::vector<Item>& items, double width,
                         bool rotate, const Layout& layout) {
    if (!layout.complete || !std::isfinite(width) || width <= 0 ||
        !std::isfinite(layout.height) || layout.height < 0 ||
        layout.placements.size() != items.size()) return false;
    std::vector<int> seen(items.size(), 0);
    double height = 0;
    for (std::size_t j = 0; j < layout.placements.size(); ++j) {
        const auto& r = layout.placements[j];
        if (r.item < 0 || r.item >= int(items.size()) || seen[r.item]++) return false;
        if (!std::isfinite(r.x) || !std::isfinite(r.y) || !std::isfinite(r.width) ||
            !std::isfinite(r.length) || r.width <= 0 || r.length <= 0 ||
            r.x < -eps || r.y < -eps || r.x + r.width > width + eps) return false;
        const auto& a = items[r.item];
        bool direct = std::abs(r.width - a.width) <= eps && std::abs(r.length - a.length) <= eps;
        bool turned = rotate && std::abs(r.width - a.length) <= eps && std::abs(r.length - a.width) <= eps;
        if (!direct && !turned) return false;
        height = std::max(height, r.y + r.length);
        for (std::size_t k = 0; k < j; ++k) {
            const auto& b = layout.placements[k];
            if (std::min(r.x+r.width,b.x+b.width) - std::max(r.x,b.x) > eps &&
                std::min(r.y+r.length,b.y+b.length) - std::max(r.y,b.y) > eps) return false;
        }
    }
    return std::abs(height - layout.height) <= eps;
}

struct PackingParameters {
    // HSA Fig. 7 names T, M and cooling alpha but does not report their values.
    // Require explicit values rather than inventing "paper defaults".
    double temperature, cooling;
    int M;
    PackingParameters(double t, double a, int m) : temperature(t), cooling(a), M(m) {
        if (!std::isfinite(t) || t <= 0 || !std::isfinite(a) || a <= 0 || a > 1 || m < 0)
            throw std::invalid_argument("invalid explicit HSA packing SA parameters");
    }
};

inline PackingResult packing_search(const std::vector<Item>& items, double width,
                                    bool rotate, const Construction& construct,
                                    const PackingParameters& parameters,
                                    std::mt19937& rng, const Stop& stop) {
    if (!construct) throw std::logic_error("HSA reference [12] construction/score implementation is missing");
    if (!std::isfinite(width) || width <= 0) throw std::invalid_argument("invalid strip width");
    for (const auto& it : items)
        if (!std::isfinite(it.length) || !std::isfinite(it.width) || it.length <= 0 || it.width <= 0)
            throw std::invalid_argument("invalid item dimensions");
    PackingResult result;
    std::vector<int> current(items.size());
    std::iota(current.begin(), current.end(), 0);
    // Fig. 6: descending PERIMETER (not area, width or length portfolios).
    std::stable_sort(current.begin(), current.end(), [&](int a, int b) {
        return items[a].length + items[a].width > items[b].length + items[b].width;
    });
    auto evaluate = [&](const std::vector<int>& sequence) {
        if (stop()) { result.interrupted = true; return Layout{}; }
        Layout layout = construct(items, sequence, width, rotate, stop);
        ++result.constructions;
        if (stop()) result.interrupted = true;
        return layout;
    };
    // Discarded constructions do not become packing certificates. Validate
    // the initial witness and every strict new best; these are the only
    // layouts that can be returned. The independent result audit checks them
    // again after route search. This avoids O(items^2) checks on millions of
    // temporary Leung constructions without changing scores or random draws.
    auto verify_best = [&](const Layout& layout) {
        if (layout.complete && !verify_strip(items, width, rotate, layout))
            throw std::runtime_error("HSA construction emitted an invalid strip witness");
    };
    result.best = evaluate(current);
    result.sequence = current;
    verify_best(result.best);
    if (!result.best.complete || result.interrupted || items.size() < 2) return result;

    // Fig. 6: one nested swap sweep; keep X <- X' on strict height improvement.
    for (std::size_t i = 0; i + 1 < items.size(); ++i) {
        for (std::size_t j = i + 1; j < items.size(); ++j) {
            if (stop()) { result.interrupted = true; return result; }
            // Interchanging identical dimensions cannot change any score,
            // skyline or height. Skip this proven null move (no RNG involved).
            if (items[current[i]].length == items[current[j]].length &&
                items[current[i]].width == items[current[j]].width) continue;
            auto candidate = current;
            std::swap(candidate[i], candidate[j]);
            Layout layout = evaluate(candidate);
            if (layout.complete && layout.height < result.best.height - eps) {
                verify_best(layout);
                result.best = std::move(layout); result.sequence = candidate; current = candidate;
            }
            if (result.interrupted) return result;
        }
    }
    double temperature = parameters.temperature;
    std::uniform_int_distribution<int> pick(0, int(items.size())-1);
    std::uniform_real_distribution<double> uniform(0,1);
    // Fig. 7 literally specifies i = 0 ... M (inclusive) and an acceptance
    // exponent (besth - currenth)/T, not (previoush - currenth)/T.
    for (int k = 0; k <= parameters.M; ++k) {
        if (stop()) { result.interrupted = true; break; }
        auto candidate = current;
        int i = pick(rng), j = pick(rng);
        while (j == i) j = pick(rng);
        std::swap(candidate[i], candidate[j]);
        Layout layout = evaluate(candidate); ++result.sa_trials;
        if (layout.complete) {
            if (layout.height < result.best.height - eps) {
                verify_best(layout);
                result.best = std::move(layout); result.sequence = candidate; current = candidate;
                ++result.sa_accepted;
            } else {
                double exponent = (result.best.height - layout.height) / std::max(temperature, 1e-300);
                if (uniform(rng) < std::exp(std::min(0.0, exponent))) {
                    current = candidate; ++result.sa_accepted;
                }
            }
        }
        temperature *= parameters.cooling;
        if (result.interrupted) break;
    }
    return result;
}
} // namespace hsa
