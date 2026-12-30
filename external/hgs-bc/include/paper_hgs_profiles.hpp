#pragma once

namespace modern {
// Santini: author PDF section 3.4, Algorithm 2, experimental section and Table 1 BC.
struct SantiniPaperProfile {
    double root_seconds = 1200;
    int child_generations = 1000;
    int target_subproblem_size = 200;
    int decomposition_interval = 1000;
    double elite_fraction = .10;
    bool warm_start = false;
};
} // namespace modern
