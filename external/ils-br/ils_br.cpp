// Industrial adaptation of Dominguez et al. (JORS 2016, doi:10.1057/jors.2015.48).
// Figures 3 and 4 define the search. The local ordering rule is documented in README.md.
// Industrial loading is unrestricted. The supplemental build uses Figure 5.
#include "br_data.hpp"

namespace {
using Solution = vector<R>;
constexpr double alpha = .30;

// Figure 3. Only a strict improvement earns credit. A single smaller
// deterioration may spend it. A rejected move leaves the base unchanged.
struct Demon {
    double credit = 0;
    bool accept(double delta) {
        if (delta < -E) {
            credit = -delta;
            return true;
        }
        if (delta > E && delta < credit - E) {
            credit = 0;
            return true;
        }
        return false;
    }
};

struct Search {
    D& d;
    mt19937 rng;
#ifdef ILS_BR_ORIGINAL
    ils_loading::Loader loader;
#endif
    const vector<Edge> savings;
    geometric_distribution<int> rank{alpha};
    size_t iterations = 0, improvements = 0, downgrades = 0, cache_hits = 0;
    size_t edges_drawn = 0, merges = 0, route_hits = 0, reused_orders = 0;
    unordered_map<string, vector<int>> seen_orders;

    Search(D& data, unsigned seed) : d(data), rng(seed),
#ifdef ILS_BR_ORIGINAL
        loader(seed),
#endif
        savings(savings_list(d)) {}

    double cost(const R& route) const {
        const auto& first = d.c.at(route.x.at(0));
        double km = road(d, first.a, first.b);
        for (size_t i = 1; i < route.x.size(); ++i)
            km += road(d, d.c[route.x[i-1]].b, d.c[route.x[i]].b);
        return d.v.at(route.v).c * km + 500.0 * (route.x.size() - 1);
    }
    double cost(const Solution& solution) const {
        double total = 0;
        for (const auto& route : solution) total += cost(route);
        return total;
    }

    // Smallest weight-capable, cost-improving vehicle with a certified layout.
    // The cache stores successes alone. A heuristic miss proves no infeasibility.
    bool assign(R& route, double upper) {
        double weight = 0;
        vector<It> items;
        for (int i : route.x) {
            weight += d.c[i].z;
            items.insert(items.end(), d.c[i].x.begin(), d.c[i].x.end());
        }
        for (int v = 0; v < int(d.v.size()); ++v) {
            const auto& vehicle = d.v[v];
            if (weight > vehicle.q + E) continue;
            route.v = v;
            if (cost(route) + E >= upper) break;  // rates are increasing
#ifdef ILS_BR_ORIGINAL
            if (loader.check(route.x, v, items, vehicle, cache_hits)) return true;
#else
            if (eq::layouts.count(eq::key(route.x, v))) {
                ++cache_hits;
                return true;
            }
            if (pack(items, vehicle, rng)) {
                eq::remember(route.x, v);
                return true;
            }
#endif
        }
        return false;
    }

    // CWS concatenates at the selected endpoints. Keep this order for pricing.
    bool join(const R& a, const R& b, int u, int v, R& out) {
        if (a.x.size() + b.x.size() > 4) return false;
        if ((u != a.x.front() && u != a.x.back()) ||
            (v != b.x.front() && v != b.x.back())) return false;
        out.x = a.x;
        if (u == a.x.front()) reverse(out.x.begin(), out.x.end());
        if (v == b.x.front()) out.x.insert(out.x.end(), b.x.begin(), b.x.end());
        else out.x.insert(out.x.end(), b.x.rbegin(), b.x.rend());
        return assign(out, cost(a) + cost(b));
    }

    // Figure 4. A subset inherits the sorted savings of its own edges.
    // Draw geometrically biased ranks without replacement, truncating by
    // resampling when the current list has fewer elements than the draw.
    Solution pack_and_route(const vector<int>& nodes) {
        vector<int> owner(d.c.size(), -1);
        Solution solution;
        solution.reserve(nodes.size());
        for (int i : nodes) {
            if (owner.at(i) != -1) throw logic_error("duplicate fixed order");
            R route{{i}, -1};
            if (!assign(route, I)) throw SingletonPackingUnknown(i);
            owner[i] = int(solution.size());
            solution.push_back(std::move(route));
        }
        deque<pair<int, int>> pending;
        for (const auto& e : savings)
            if (owner[e.u] >= 0 && owner[e.v] >= 0) pending.emplace_back(e.u, e.v);
        while (!pending.empty()) {
            if ((edges_drawn++ & 511) == 0) eq::checkpoint();
            int k;
            do { k = rank(rng); } while (k >= int(pending.size()));
            auto [u, v] = pending[k];
            pending.erase(pending.begin() + k);
            const int a = owner[u], b = owner[v];
            R merged;
            if (a == b || !join(solution[a], solution[b], u, v, merged)) continue;
            for (int i : solution[b].x) owner[i] = a;
            solution[a] = std::move(merged);
            solution[b].x.clear();
            ++merges;
        }
        erase_if(solution, [](const R& r) { return r.x.empty(); });
        return solution;
    }

    // Several fixed orders can share a stop. Nonmetric roads can make an
    // illegal return to that stop cheaper than any legal permutation.
    bool single_visit(const R& route) const {
        const auto& x = route.x;
        for (size_t i = 2; i < x.size(); ++i) {
            const auto& city = d.c[x[i]].b;
            if (city == d.c[x[i-1]].b) continue;
            for (size_t j = 0; j + 1 < i; ++j)
                if (city == d.c[x[j]].b) return false;
        }
        return true;
    }

    // Project implementation of improveNodesOrder (Juan et al., 2011, Fig. 7).
    // Enumerate only this already packed route (<= 4! orders). Keep its
    // vehicle, certificate, and the incoming order when it ties for best.
    void improve_nodes_order(R& route) const {
        R candidate = route;
        auto& x = candidate.x;
        double best = single_visit(route) ? cost(route) : I;
        sort(x.begin(), x.end());
        do {
            if (!single_visit(candidate)) continue;
            const double value = cost(candidate);
            if (value < best - E) {
                best = value;
                route.x = x;
            }
        } while (next_permutation(x.begin(), x.end()));
        if (best == I) throw logic_error("no legal order for a packed route");
    }

    // Figure 3, line 8. Cache only fully improved orders within this run.
    // A different vehicle changes the rate, not the minimizing visit order.
    void apply_cache(Solution& solution) {
        for (auto& r : solution) {
            if (r.x.size() < 2) continue;
            eq::checkpoint();
            const auto key = eq::key(r.x, -1);
            const auto entry = seen_orders.find(key);
            if (entry != seen_orders.end()) {
                ++route_hits;
                const R previous{entry->second, r.v};
                if (!single_visit(r) || cost(previous) < cost(r) - E) {
                    r.x = previous.x;
                    ++reused_orders;
                    continue;
                }
            }
            improve_nodes_order(r);
            seen_orders.insert_or_assign(key, r.x);
        }
    }

    // The paper specifies random adjacent routes, without a size law.
    // Order centroids around the customer centroid on the MS-BR MDS map;
    // draw a circular block, keeping at least one route outside if possible.
    Solution perturb(const Solution& base) {
        const int n = int(base.size());
        double x0 = 0, y0 = 0;
        for (const auto& c : d.c) {
            auto point = d.xy.at(c.b);
            x0 += point[0]; y0 += point[1];
        }
        x0 /= d.c.size(); y0 /= d.c.size();
        vector<pair<double, int>> angles;
        for (int i = 0; i < n; ++i) {
            double x = 0, y = 0;
            for (int id : base[i].x) {
                auto point = d.xy.at(d.c[id].b);
                x += point[0]; y += point[1];
            }
            angles.emplace_back(atan2(y / base[i].x.size() - y0, x / base[i].x.size() - x0), i);
        }
        sort(angles.begin(), angles.end());
        const int start = uniform_int_distribution<int>(0, n-1)(rng);
        const int count = n <= 2 ? n : uniform_int_distribution<int>(2, n-1)(rng);
        vector<int> nodes;
        vector<bool> removed(n);
        for (int j = 0; j < count; ++j) {
            const int i = angles[(start+j) % n].second;
            removed[i] = true;
            nodes.insert(nodes.end(), base[i].x.begin(), base[i].x.end());
        }
        auto next = pack_and_route(nodes);
        apply_cache(next);
        for (int i = 0; i < n; ++i) if (!removed[i]) next.push_back(base[i]);
        return next;
    }

    void publish(const Solution& solution, double total) {
        vector<eq::Route> routes;
        for (const auto& r : solution) routes.push_back(eq::route(r.x, r.v, true));
        eq::publish(routes, total, d.c.size());
    }

    void run() {
        eq::set_phase("ils_initial");
        vector<int> all(d.c.size());
        iota(all.begin(), all.end(), 0);
        auto base = pack_and_route(all);
        // The first incumbent must meet the same stop rule as reconstructions.
        apply_cache(base);
        double base_cost = cost(base), best = base_cost;
        publish(base, best);
        Demon demon;
        eq::set_phase("ils_reconstruction");
        while (base.size() > 1) {
            eq::checkpoint();
            auto candidate = perturb(base);
            ++iterations;
            const double value = cost(candidate);
            const double delta = value - base_cost;
            if (!demon.accept(delta)) continue;
            if (delta > 0) ++downgrades;
            else ++improvements;
            base = std::move(candidate);
            base_cost = value;
            if (value + E < best) {
                best = value;
                publish(base, best);
            }
        }
    }

    ~Search() {
        cerr << "ILS_BR alpha=" << alpha << " order=local-permutation-v1 iterations=" << iterations
             << " upgrades=" << improvements << " downgrades=" << downgrades
             << " edges=" << edges_drawn << " merges=" << merges
             << " cache_hits=" << cache_hits << " route_hits=" << route_hits
             << " reused_orders=" << reused_orders << '\n';
    }
};
}  // namespace

#ifndef ILS_BR_TEST
int main(int argc, char** argv) {
    try {
        if (argc != 4 || !eq::enabled) throw invalid_argument("use run.py ils-br");
        D data;
        if (!load(argv[1], argv[2], data)) throw runtime_error("input load failed");
        init_geometry(data, argv[1]);
        Search search(data, stoul(argv[3]));
        search.run();
    } catch (const eq::Deadline&) {
        return 0;
    } catch (const exception& e) {
        cerr << e.what() << '\n';
        return 2;
    }
    return 0;
}
#endif
