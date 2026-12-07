// Industrial adapter for the MIT-licensed archived PyVRP operators.
// Original operator admissibility and apply() are preserved. Candidate apply()
// runs on copies of at most two short routes; no generic-distance pruning is
// reused for vehicle-dependent costs or order-dependent Skyline recognition.
#pragma once
#include "Route.h"
#include "CostEvaluator.h"
#include <memory>
#include <cmath>

namespace pyvrp::search {
inline std::vector<int> industrialVisits(Route const& route) {
    std::vector<int> visits;
    for (auto* node=route.startDepot.next; !node->isDepot(); node=node->next)
        visits.push_back(int(node->client));
    return visits;
}
inline Cost industrialCost(ProblemData const& data, std::vector<int> const& visits,
                           size_t type, CostEvaluator const& evaluator) {
    Load load=0;
    for (int i:visits) load+=data.client(i).demand;
    return static_cast<Cost>(data.industrialRouteCost(visits,type))
           +evaluator.loadPenalty(load,data.vehicleType(type).capacity);
}
struct IndustrialRouteCopy {
    Route route;
    std::vector<std::unique_ptr<Route::Node>> nodes;
    IndustrialRouteCopy(ProblemData const& data, Route const& source)
        : route(data,source.idx,source.vehicleType()) {
        route.startDepot.prev=route.startDepot.next=&route.endDepot;
        route.endDepot.prev=route.endDepot.next=&route.startDepot;
        route.startDepot.tw=route.startDepot.twBefore={route.startDepot.client,data.client(route.startDepot.client)};
        route.endDepot.tw=route.endDepot.twAfter={route.endDepot.client,data.client(route.endDepot.client)};
        auto* after=&route.startDepot;
        for (auto* original:source) {
            nodes.push_back(std::make_unique<Route::Node>(original->client));
            auto* node=nodes.back().get(); node->tw={node->client,data.client(node->client)};
            node->insertAfter(after); after=node;
        }
        route.update();
    }
};
template<class Apply>
inline Cost industrialDelta(ProblemData const& data, Route::Node* U, Route::Node* V,
                             CostEvaluator const& evaluator, Apply&& apply) {
    IndustrialRouteCopy first(data,*U->route);
    std::unique_ptr<IndustrialRouteCopy> second;
    if (U->route!=V->route) second=std::make_unique<IndustrialRouteCopy>(data,*V->route);
    Route& a=first.route;
    Route& b=second?second->route:a;
    auto locate=[](Route& copy,Route::Node* original) {
        if(original==&original->route->startDepot) return &copy.startDepot;
        if(original==&original->route->endDepot) return &copy.endDepot;
        return copy[original->position];
    };
    auto* u=locate(a,U); auto* v=locate(b,V);
    Cost old=industrialCost(data,industrialVisits(a),a.vehicleType(),evaluator);
    if (&a!=&b) old+=industrialCost(data,industrialVisits(b),b.vehicleType(),evaluator);
    apply(u,v);
    Cost next=industrialCost(data,industrialVisits(a),a.vehicleType(),evaluator);
    if (&a!=&b) next+=industrialCost(data,industrialVisits(b),b.vehicleType(),evaluator);
    if (!std::isfinite(static_cast<double>(next))) return std::numeric_limits<Cost>::max();
    return next-old;
}
} // namespace pyvrp::search
