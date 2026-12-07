#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace modern {
// Source contracts for the HGS ports, not evidence that the ports are complete.
// Santini: author PDF section 3.4, Algorithm 2, experimental section and Table 1 BC.
struct SantiniPaperProfile {
    double root_seconds = 1200;
    int child_generations = 1000;
    int target_subproblem_size = 200;
    int decomposition_interval = 1000;
    double elite_fraction = .10;
    bool warm_start = false;
};

// Wouda R1 Table 3 and archived configs/cvrp.toml, commit 3c4679e3.
struct WoudaPaperProfile {
    double repair_probability = .50;
    int restart_after_nonimproving = 20000;
    int min_population = 25, generation_size = 40, elite = 4, close = 5;
    double diversity_low = .1, diversity_high = .5;
    int granular = 20;
    bool symmetric_proximity = true, symmetric_neighbours = true;
    double initial_capacity_penalty = 20, initial_time_warp_penalty = 0;
    double repair_booster = 12;
    int penalty_update_registrations = 100;
    double penalty_increase = 1.25, penalty_decrease = .85, target_feasible = .43;
    std::array<const char*, 11> node_operators = {"Exchange10", "Exchange20", "Exchange30",
        "Exchange11", "Exchange21", "Exchange31", "Exchange22", "Exchange32", "Exchange33",
        "MoveTwoClientsReversed", "TwoOpt"};
    std::array<const char*, 2> route_operators = {"RelocateStar", "SwapStar"};
    // S must come from verified performance evidence, never a guessed default.
    double seconds(int n, double verified_single_thread_score) const {
        if (n < 1 || !std::isfinite(verified_single_thread_score) || verified_single_thread_score <= 0)
            throw std::runtime_error("Wouda paper budget requires n>0 and independently verified hardware score");
        return double(n) * 240.0 / 100.0 * 2183.0 / verified_single_thread_score;
    }
};
} // namespace modern
