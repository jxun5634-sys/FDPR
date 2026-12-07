#pragma once

namespace genvrp {
// Published Algorithm 2, p.551, lines3,12--17,20.
// Best means the current restart's best, and diversification clears the count:
// these two unspecified details retain the archive convention by user decision.
struct PaperStagnation {
    int value = 0;
    void observe(bool feasible, bool improvedRestartBest) {
        if(feasible) {
            if(improvedRestartBest) value = 0;
            else ++value;
        }
    }
    bool diversify(int threshold) const { return value > threshold; }
    void reset() { value = 0; }
};
}
