#include "open_paths.hpp"

// Enumerate all permutations of every 1..4-city subset before search. Each
// entry stores its FP64 distance and the 2-bit positions of the winning tour.
extern "C" int fdpr_build_open_paths(const double* matrix, int n,
                                     double* distances, std::uint8_t* codes,
                                     std::size_t capacity) {
    try {
        fdpr_paths::Index index(n);
        if (capacity != index.size || !matrix || !distances || !codes) return 1;
        std::size_t built = 0;
        for (int k = 1; k <= std::min(n, 4); ++k) {
            int cities[4]{};
            auto fill = [&](auto&& self, int depth, int first) -> void {
                if (depth < k) {
                    for (int i = first; i <= n - k + depth; ++i) {
                        cities[depth] = i;
                        self(self, depth + 1, i + 1);
                    }
                    return;
                }
                int perm[] = {0, 1, 2, 3};
                double best = std::numeric_limits<double>::infinity();
                std::uint8_t code = 0;
                do {
                    int prev = n;
                    double d = 0.0;
                    for (int j = 0; j < k; ++j) {
                        int next = cities[perm[j]];
                        d += matrix[prev * (n + 1) + next];
                        prev = next;
                    }
                    // Lexicographic enumeration keeps the first minimum on ties.
                    if (d < best) {
                        best = d;
                        code = 0;
                        for (int j = 0; j < k; ++j) code |= perm[j] << (2 * j);
                    }
                } while (std::next_permutation(perm, perm + k));
                if (!std::isfinite(best)) throw std::invalid_argument("non-finite path");
                const auto slot = index.rank(cities, k);
                distances[slot] = best;
                codes[slot] = code;
                ++built;
            };
            fill(fill, 0, 0);
        }
        return built == capacity ? 0 : 2;
    } catch (...) {
        return 3;
    }
}
