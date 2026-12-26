// Equal-wall-time entry. FDPR packing on all load checks.
// Only complete solutions at observation boundaries are eligible incumbents.
#include <array>
#include <chrono>
#include <csignal>
#include <limits>
#include <unordered_map>
#include <vector>
#include <string>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <stdexcept>

namespace timed_sa {
using Clock = std::chrono::steady_clock;
using Layout = std::vector<std::array<double, 4>>;
Clock::time_point start;
double budget = 0, incumbent = std::numeric_limits<double>::infinity();
volatile std::sig_atomic_t interrupted = 0;
const char* phase = "loading";
Layout last_layout;
std::unordered_map<std::string, Layout> layouts;
struct Deadline {};
double elapsed() { return std::chrono::duration<double>(Clock::now() - start).count(); }
void checkpoint() {
  if (interrupted || elapsed() >= budget) throw Deadline{};
}
void signal_handler(int) { interrupted = 1; }
template<class R> void capture(const R& rects) {
  last_layout.clear();
  for (const auto& r : rects) last_layout.push_back({r.x, r.y, r.w, r.l});
}
template<class I, class V> void grid(const I& items, const V& v, int direct) {
  const bool rotate = direct < static_cast<int>(items.size());
  double w = rotate ? items[0].l : items[0].w;
  double l = rotate ? items[0].w : items[0].l;
  int columns = static_cast<int>(std::floor((v.w + 1e-8) / w));
  last_layout.clear();
  for (size_t i = 0; i < items.size(); ++i)
    last_layout.push_back({(i % columns) * w, (i / columns) * l, w, l});
}
template<class S, class Q> void observe(S& solver, const Q& solution);
}

#define SA_CHECKPOINT() timed_sa::checkpoint()
#define SA_OBSERVE(solver, solution) timed_sa::observe(solver, solution)
#define SA_PHASE(name) (timed_sa::phase = name)
#define SA_PACK_WITNESS(layout) timed_sa::capture(layout)
#define SA_GRID_WITNESS(items, vehicle, direct) timed_sa::grid(items, vehicle, direct)
#define SA_CACHE_WITNESS(key) (timed_sa::layouts[key] = timed_sa::last_layout)
#define SA_TIMED_ENTRY
#include "sa_cds_2022.cpp"

namespace timed_sa {
template<class S, class Q> void observe(S& solver, const Q& solution) {
  checkpoint();
  double value = solver.cost(solution);
  if (value >= incumbent - EPS) return;
  // All route packing certificates already exist: no extra search or RNG calls.
  std::vector<int> seen(solver.d.c.size());
  for (const auto& r : solution) {
    if (r.c.empty() || r.c.size() > 4 || r.v < 0 || r.v >= int(solver.d.v.size()))
      throw std::runtime_error("invalid observed route");
    for (int i : r.c)
      if (i < 0 || i >= int(seen.size()) || seen[i]++)
        throw std::runtime_error("invalid observed coverage");
    if (!layouts.count(solver.key(r.c, r.v)))
      throw std::runtime_error("missing observed packing certificate");
  }
  for (int n : seen) if (n != 1) throw std::runtime_error("incomplete observed solution");
  std::ostringstream out;
  out << std::setprecision(17) << "{\"event\":\"incumbent\",\"phase\":\"" << phase
      << "\",\"cost\":" << value << ",\"customers\":" << seen.size() << ",\"routes\":[";
  bool first = true;
  for (const auto& r : solution) {
    if (!first) out << ',';
    first = false;
    out << "{\"vehicle_index\":" << r.v << ",\"customers\":[";
    const auto visits = industrial_paths::paths.visits(r.c);
    for (size_t i = 0; i < visits.size(); ++i) { if (i) out << ','; out << visits[i]; }
    out << "],\"rectangles\":[";
    const auto& rects = layouts.at(solver.key(r.c, r.v));
    for (size_t i = 0; i < rects.size(); ++i) {
      if (i) out << ',';
      out << '[' << rects[i][0] << ',' << rects[i][1] << ',' << rects[i][2] << ',' << rects[i][3] << ']';
    }
    out << "]}";
  }
  checkpoint();
  out << "],\"solver_elapsed_seconds\":" << elapsed() << '}';
  std::cout << out.str() << std::endl;
  incumbent = value;
}
}

int main(int argc, char** argv) {
  using namespace timed_sa;
  start = unified_combo::start();
  if (argc != 6) {
    std::cerr << "usage: sa_cds_2022_timed orders.csv distance.csv seed Len seconds\n";
    return 2;
  }
  try {
    budget = std::stod(argv[5]);
    int len = std::stoi(argv[4]), seed = std::stoi(argv[3]);
    if (!std::isfinite(budget) || budget <= 0 || len < 1 || len > 100000000)
      throw std::runtime_error("invalid budget or Len");
    std::signal(SIGTERM, signal_handler);
    std::signal(SIGINT, signal_handler);
    Data d;
    if (!load(argv[1], argv[2], d)) throw std::runtime_error("input load failed");
    checkpoint();
    industrial_paths::paths.load(d.c.size());
    Solver solver(d, seed);
    auto result = solver.run(len);
    observe(solver, result.first);
    std::cout << std::setprecision(17)
              << "{\"event\":\"stop\",\"reason\":\"native_stop\",\"native_cost\":"
              << result.second << ",\"phase\":\"" << phase
              << "\",\"solver_elapsed_seconds\":" << elapsed() << "}" << std::endl;
  } catch (const Deadline&) {
    std::cout << std::setprecision(17) << "{\"event\":\"stop\",\"reason\":\"deadline\",\"phase\":\""
              << phase << "\",\"solver_elapsed_seconds\":" << elapsed() << "}" << std::endl;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 3;
  }
  return 0;
}
