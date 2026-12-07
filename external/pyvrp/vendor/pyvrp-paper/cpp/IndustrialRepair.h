// Industrial adaptation; archived SREX selection/two-child construction stays
// unchanged. Only restore hard cardinality/packing when assigning/inserting.
#pragma once
#include "CostEvaluator.h"
#include <cmath>
#include <numeric>

namespace pyvrp {
inline double industrialValue(ProblemData const& data,std::vector<int> const& visits,
                              size_t type,CostEvaluator const& ce) {
    Load load=0; for(int c:visits) load+=data.client(c).demand;
    return double(data.industrialRouteCost(visits,type))
          +double(ce.loadPenalty(load,data.vehicleType(type).capacity));
}
inline std::vector<Solution::Route> industrialRepair(
    ProblemData const& data, std::vector<std::vector<int>> visits,
    std::vector<size_t> types, std::vector<bool> missing, CostEvaluator const& ce);

// Fixed-order type optimisation for the unlimited industrial fleet only.
// Weight remains soft under the caller's normal or boosted penalty.
inline Solution industrialReselectTypes(ProblemData const& data,Solution const& solution,
                                       CostEvaluator const& ce,bool& changed) {
    changed=false;std::vector<Solution::Route> result;
    for(auto const& route:solution.getRoutes()) {
        std::vector<int> visits(route.begin(),route.end());size_t selected=route.vehicleType();
        double best=industrialValue(data,visits,selected,ce);
        for(size_t t=0;t<data.numVehicleTypes();++t) {
            double value=industrialValue(data,visits,t,ce);
            if(std::isfinite(value) && value<best-1e-7){selected=t;best=value;}
        }
        changed|=selected!=route.vehicleType();result.emplace_back(data,visits,selected);
    }
    return changed?Solution(data,result):solution;
}
inline std::vector<Solution::Route> industrialRepair(
    ProblemData const& data, std::vector<std::vector<int>> visits,
    std::vector<size_t> types, std::vector<bool> missing, CostEvaluator const& ce) {
    if(visits.size()!=types.size() || missing.size()!=data.numClients()+1)
        throw std::runtime_error("industrial repair dimensions");
    // Retain inherited type whenever hard feasible, including overweight.
    // Otherwise try another type; if no type fits, reinsert this route's clients.
    for(size_t r=0;r<visits.size();++r) {
        if(std::isfinite(industrialValue(data,visits[r],types[r],ce))) continue;
        double best=INFINITY; size_t selected=0;
        for(size_t t=0;t<data.numVehicleTypes();++t) {
            double value=industrialValue(data,visits[r],t,ce);
            if(value<best) {best=value;selected=t;}
        }
        if(std::isfinite(best)) types[r]=selected;
        else {for(int c:visits[r]) missing[c]=true;visits[r].clear();}
    }
    for(size_t c=1;c<missing.size();++c) if(missing[c]) {
        // Ascending client order and nearest-centroid route, as archived repair.
        // Move to the next nearest only when every insertion violates a hard rule.
        std::vector<std::pair<double,size_t>> near;
        for(size_t r=0;r<visits.size();++r) if(!visits[r].empty()) {
            double x=0,y=0; for(int i:visits[r]) {x+=double(data.client(i).x); y+=double(data.client(i).y);}
            x/=visits[r].size();y/=visits[r].size();
            near.emplace_back(std::hypot(double(data.client(c).x)-x,double(data.client(c).y)-y),r);
        }
        std::stable_sort(near.begin(),near.end());
        bool inserted=false;
        for(auto [distance,r]:near) {
            double best=INFINITY; std::vector<int> chosen;
            for(size_t p=0;p<=visits[r].size();++p) {
                auto trial=visits[r];trial.insert(trial.begin()+p,int(c));
                double value=industrialValue(data,trial,types[r],ce);
                if(value<best) {best=value;chosen=std::move(trial);}
            }
            if(std::isfinite(best)) {visits[r]=std::move(chosen);inserted=true;break;}
        }
        if(inserted) continue;
        // Unlimited fleet: open a feasible singleton if existing routes cannot
        // accept this client. Choosing type minimises current penalised cost.
        double best=INFINITY;size_t selected=0;
        for(size_t t=0;t<data.numVehicleTypes();++t) {
            double value=industrialValue(data,{int(c)},t,ce);
            if(value<best) {best=value;selected=t;}
        }
        if(!std::isfinite(best)) throw std::runtime_error("client has no hard-feasible vehicle");
        visits.push_back({int(c)});types.push_back(selected);
    }
    std::vector<Solution::Route> result;
    for(size_t r=0;r<visits.size();++r) if(!visits[r].empty()) result.emplace_back(data,visits[r],types[r]);
    return result;
}
} // namespace pyvrp
