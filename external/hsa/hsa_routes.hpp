#pragma once
#include "industrial_data.hpp"
#include "leung2011_construction.hpp"
#include "hsa_swarm.hpp"
#include <memory>
#include <set>

namespace hsa {
struct Route {
    std::vector<int> customers;
    int vehicle = 0;
    std::shared_ptr<const Layout> layout;
    Evaluation evaluation;
};
using Routes = std::vector<Route>;

// Section 3.9: trie of previously checked loading configurations. The UO/UR
// variant permits reuse across visiting orders. Witnesses accompany heights.
class PackingTrie {
    struct Node {
        std::map<int,std::unique_ptr<Node>> next;
        std::shared_ptr<const Layout> layout;
    };
    Node root;
    std::size_t bytes = 0, budget;
    static std::vector<int> key(std::vector<int> customers, int vehicle) {
        std::sort(customers.begin(),customers.end());
        customers.insert(customers.begin(),-vehicle-1); return customers;
    }
public:
    std::size_t hits = 0, misses = 0, resets = 0;
    explicit PackingTrie(std::size_t limit) : budget(limit) {}
    std::shared_ptr<const Layout> find(const std::vector<int>& customers, int vehicle) {
        const Node* node = &root;
        for (int k : key(customers,vehicle)) {
            auto found = node->next.find(k);
            if (found == node->next.end()) { ++misses; return {}; }
            node = found->second.get();
        }
        if (node->layout) ++hits; else ++misses;
        return node->layout;
    }
    void store(const std::vector<int>& customers, int vehicle, std::shared_ptr<const Layout> layout) {
        auto keys = key(customers,vehicle);
        // Explicit approximate-memory budget; source paper reports no number.
        std::size_t reserve = sizeof(Layout) + layout->placements.capacity()*sizeof(Placement) +
                              keys.size()*(sizeof(Node)+64);
        if (reserve > budget) return;
        if (bytes + reserve > budget) { root = Node{}; bytes = 0; ++resets; }
        Node* node = &root;
        for (int k : keys) {
            auto& child = node->next[k];
            if (!child) child = std::make_unique<Node>();
            node = child.get();
        }
        node->layout = std::move(layout); bytes += reserve;
    }
};

class RouteSearch {
    const IndustrialData& data;
    std::mt19937& rng;
    PackingParameters packing_parameters;
    Stop stop;
    bool rotate;
    int pick(int n) { return std::uniform_int_distribution<int>(0,n-1)(rng); }
    std::pair<int,int> customer_at(const Routes& routes, int index) const {
        for (int r = 0; r < int(routes.size()); ++r) {
            if (index < int(routes[r].customers.size())) return {r,index};
            index -= int(routes[r].customers.size());
        }
        throw std::logic_error("customer index not in solution");
    }
public:
    Penalties penalties{1,1};
    PackingTrie cache;
    std::size_t packing_calls = 0, constructions = 0;
    RouteSearch(const IndustrialData& d, std::mt19937& r, PackingParameters pp,
                Stop s, bool rotation = true, std::size_t cache_bytes = 64*1024*1024)
        : data(d), rng(r), packing_parameters(pp), stop(std::move(s)), rotate(rotation), cache(cache_bytes) {}
    bool width_possible(const std::vector<int>& ids, int vehicle) const {
        for (int id : ids) {
            const auto& o = data.orders.at(id);
            if (o.width > vehicles[vehicle].width+eps &&
                (!rotate || o.length > vehicles[vehicle].width+eps)) return false;
        }
        return true;
    }
    double weight(const std::vector<int>& ids) const {
        double z = 0; for (int id : ids) z += data.orders.at(id).weight; return z;
    }
    double area(const std::vector<int>& ids) const {
        double z = 0; for (int id : ids) z += data.orders.at(id).area(); return z;
    }
    double route_cost(const std::vector<int>& ids, int vehicle) const {
        if (ids.empty()) throw std::logic_error("empty route");
        double distance = 0;
        auto previous = data.orders.at(ids.front()).start;
        for (int id : ids) {
            const auto& o = data.orders.at(id);
            distance += data.distance(previous,o.end); previous = o.end;
        }
        return vehicles[vehicle].rate*distance + 500.*(ids.size()-1);
    }
    std::optional<Route> make_route(std::vector<int> ids, int vehicle) {
        if (stop()) return std::nullopt;
        if (ids.empty() || ids.size() > 4 || vehicle < 0 || vehicle >= 4)
            throw std::logic_error("invalid route structure");
        if (!width_possible(ids,vehicle)) return std::nullopt;
        auto layout = cache.find(ids,vehicle);
        const auto& v = vehicles[vehicle];
        if (!layout) {
            std::vector<int> canonical = ids;
            std::sort(canonical.begin(),canonical.end());
            struct Box { double l,w; };
            std::vector<Box> items;
            for(int id:canonical) {
                const auto& o=data.orders.at(id);
                items.insert(items.end(),o.quantity,Box{o.length,o.width});
            }
            ++packing_calls;
            unified_combo::Layout certificate;
            Layout load;
            if(unified_combo::pack(items,v.length,v.width,certificate)){
                load.complete=true; load.height=0;
                for(auto p:certificate) {
                    load.placements.push_back({int(load.placements.size()),p[0],p[1],p[2],p[3]});
                    load.height=std::max(load.height,p[1]+p[3]);
                }
                ++constructions;
            } else {
                // Uncertified loads only guide the penalized population. No proof of infeasibility.
                // Area excess, with a one-centimetre minimum strip excess on this integer grid.
                load.complete=false;
                load.height=std::max(v.length+0.01,area(ids)/v.width);
            }
            if(stop())return std::nullopt;
            layout=std::make_shared<Layout>(std::move(load));
            cache.store(ids,vehicle,layout);
        }
        Evaluation evaluation;
        evaluation.cost = route_cost(ids,vehicle);
        // Correct units: besth is a LENGTH in Figs. 5-7. Printed Section 3.3
        // subtracts L*W from besth; use W*max(0,besth-L), documented correction.
        evaluation.area_violation = v.width*std::max(0.,layout->height-v.length);
        evaluation.capacity_violation = std::max(0.,weight(ids)-v.capacity);
        if (evaluation.area_violation <= eps) evaluation.area_violation = 0;
        if (evaluation.capacity_violation <= eps) evaluation.capacity_violation = 0;
        evaluation.feasible = layout->complete && evaluation.area_violation == 0 && evaluation.capacity_violation == 0;
        return Route{std::move(ids),vehicle,std::move(layout),evaluation};
    }
    std::optional<Route> choose_vehicle(const std::vector<int>& ids, bool feasible_only) {
        std::optional<Route> best;
        for (int vi = 0; vi < 4; ++vi) {
            if (stop()) return std::nullopt;
            const auto& v = vehicles[vi];
            if (!width_possible(ids,vi)) continue;
            if (feasible_only && (weight(ids) > v.capacity+eps || area(ids) > v.length*v.width+eps)) continue;
            auto route = make_route(ids,vi);
            if (!route) return std::nullopt;
            if (feasible_only && !route->evaluation.feasible) continue;
            if (!best || penalties.fitness(route->evaluation) < penalties.fitness(best->evaluation)) best = std::move(route);
        }
        return best;
    }
    std::optional<Routes> feasible_initial() {
        std::vector<int> order(data.orders.size()); std::iota(order.begin(),order.end(),0);
        // Randomize equal-area ties only; preserve Section 3.5.1 area ordering.
        std::shuffle(order.begin(),order.end(),rng);
        std::stable_sort(order.begin(),order.end(),[&](int a,int b) { return data.orders[a].area() > data.orders[b].area(); });
        Routes result;
        for (int id : order) {
            if (stop()) return std::nullopt;
            int chosen = -1;
            double best_remaining = std::numeric_limits<double>::infinity();
            double best_increment = std::numeric_limits<double>::infinity();
            std::optional<Route> replacement;
            for (int r = 0; r < int(result.size()); ++r) {
                const auto& old = result[r]; const auto& v = vehicles[old.vehicle];
                if (old.customers.size() >= 4) continue;
                auto ids = old.customers; ids.push_back(id);
                if (weight(ids) > v.capacity+eps || area(ids) > v.width*v.length+eps || !width_possible(ids,old.vehicle)) continue;
                double remaining = v.width*v.length-area(ids);
                if (remaining > best_remaining+eps) continue;
                auto route = make_route(ids,old.vehicle);
                if (!route) return std::nullopt;
                if (!route->evaluation.feasible) continue;
                for (std::size_t pos = 0; pos <= old.customers.size(); ++pos) {
                    ids = old.customers; ids.insert(ids.begin()+pos,id);
                    double cost = route_cost(ids,old.vehicle), increment = cost-old.evaluation.cost;
                    if (remaining < best_remaining-eps ||
                        (std::abs(remaining-best_remaining)<=eps && increment < best_increment)) {
                        chosen = r; best_remaining = remaining; best_increment = increment;
                        replacement = *route; replacement->customers = ids; replacement->evaluation.cost = cost;
                    }
                }
            }
            if (replacement) result[chosen] = std::move(*replacement);
            else {
                // Unlimited-fleet adapter: open a vehicle when no existing route
                // accepts the order, instead of the paper's fixed-K restart.
                auto route = choose_vehicle({id},true);
                if (stop()) return std::nullopt;
                if (!route) throw std::runtime_error("No FDPR loading certificate for singleton for order " + data.orders[id].id);
                result.push_back(std::move(*route));
            }
        }
        return result;
    }
    std::optional<Routes> random_solution() {
        std::vector<int> order(data.orders.size()); std::iota(order.begin(),order.end(),0);
        std::shuffle(order.begin(),order.end(),rng);
        std::vector<std::vector<int>> groups;
        for (int id : order) {
            if (stop()) return std::nullopt;
            std::vector<int> available;
            for (int j = 0; j < int(groups.size()); ++j) if (groups[j].size() < 4) available.push_back(j);
            // Uniform choice among nonfull paths and one new-path option.
            int choice = pick(int(available.size())+1);
            if (choice == int(available.size())) groups.push_back({id});
            else {
                auto& g = groups[available[choice]];
                g.insert(g.begin()+pick(int(g.size())+1),id);
            }
        }
        Routes result;
        for (auto& group : groups) {
            std::vector<int> types;
            for (int vi = 0; vi < 4; ++vi) if (width_possible(group,vi)) types.push_back(vi);
            if (types.empty()) throw std::runtime_error("no vehicle has a finite strip for source orders");
            auto route = make_route(group,types[pick(int(types.size()))]);
            if (!route) return std::nullopt;
            result.push_back(std::move(*route));
        }
        return result;
    }
    std::optional<Routes> neighbor(const Routes& original) {
        if (stop()) return std::nullopt;
        Routes candidate = original;
        int op = pick(3);
        auto [a,i] = customer_at(candidate,pick(int(data.orders.size())));
        std::set<int> changed;
        if (op == 0) {
            int id = candidate[a].customers[i];
            candidate[a].customers.erase(candidate[a].customers.begin()+i);
            int b = pick(int(candidate.size())+1);
            if (b == int(candidate.size())) candidate.push_back(Route{});
            if (candidate[b].customers.size() >= 4) return original;
            auto& target = candidate[b].customers;
            target.insert(target.begin()+pick(int(target.size())+1),id);
            changed.insert(a); changed.insert(b);
        } else {
            if (data.orders.size() < 2) return original;
            auto [b,j] = customer_at(candidate,pick(int(data.orders.size())));
            if (a == b && i == j) return original;
            if (op == 1) std::swap(candidate[a].customers[i],candidate[b].customers[j]);
            else if (a == b) {
                if (i > j) std::swap(i,j);
                std::reverse(candidate[a].customers.begin()+i,candidate[a].customers.begin()+j+1);
            } else {
                // Section 3.6 / Fig. 10: swap rear subpaths AFTER selected nodes.
                ++i; ++j;
                auto& x = candidate[a].customers; auto& y = candidate[b].customers;
                if (i + int(y.size())-j > 4 || j + int(x.size())-i > 4) return original;
                std::vector<int> tx(x.begin()+i,x.end()), ty(y.begin()+j,y.end());
                x.erase(x.begin()+i,x.end()); y.erase(y.begin()+j,y.end());
                x.insert(x.end(),ty.begin(),ty.end()); y.insert(y.end(),tx.begin(),tx.end());
            }
            changed.insert(a); changed.insert(b);
        }
        for (int r : changed) {
            if (candidate[r].customers.empty()) continue;
            auto route = choose_vehicle(candidate[r].customers,false);
            if (!route) { if (stop()) return std::nullopt; return original; }
            candidate[r] = std::move(*route);
        }
        candidate.erase(std::remove_if(candidate.begin(),candidate.end(),[](const auto& r) { return r.customers.empty(); }),candidate.end());
        return candidate;
    }
    std::optional<Evaluation> evaluate(const Routes& routes) const {
        if (stop()) return std::nullopt;
        Evaluation result; result.feasible = true;
        std::vector<int> cover(data.orders.size());
        for (const auto& r : routes) {
            if (r.customers.empty() || r.customers.size() > 4 || !r.layout || (r.evaluation.feasible && !r.layout->complete))
                throw std::logic_error("incomplete route in HSA population");
            for (int id : r.customers)
                if (id < 0 || id >= int(cover.size()) || cover[id]++) throw std::logic_error("coverage violation");
            result.cost += r.evaluation.cost;
            result.area_violation += r.evaluation.area_violation;
            result.capacity_violation += r.evaluation.capacity_violation;
            result.feasible = result.feasible && r.evaluation.feasible;
        }
        if (std::find(cover.begin(),cover.end(),0) != cover.end()) throw std::logic_error("missing customer");
        return result;
    }
    static double similarity(const Routes& a, const Routes& b) {
        // Open-route adaptation: virtual start -> first customer, then actual
        // directed customer edges. No artificial return-to-depot edge.
        auto edges = [](const Routes& s) {
            std::set<std::pair<int,int>> result;
            for (const auto& r : s) { int last = -1; for (int id : r.customers) { result.insert({last,id}); last = id; } }
            return result;
        };
        auto x = edges(a), y = edges(b); std::size_t common = 0;
        for (const auto& e : x) common += y.count(e);
        return x.empty() && y.empty() ? 1. : 2.*common/(x.size()+y.size());
    }
};
} // namespace hsa
