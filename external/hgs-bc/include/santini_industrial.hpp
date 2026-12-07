#pragma once
#include "Genetic.h"
#include "hgs_industrial.hpp"
#include "paper_hgs_profiles.hpp"

namespace modern {
inline void santini_diagnostics_json(std::ostream& out,genvrp::Params const& p) {
    out<<"\"adaptation_version\":\"V18-split-capacity-guard\",\n\"diagnostics\":{\"levels\":[";
    bool first=true;
    for(auto const& [level,d]:p.industrialDiagnostics->levels){if(!first)out<<',';first=false;
        out<<"{\"level\":"<<level<<",\"ls_calls\":"<<d.lsCalls<<",\"feasible_after\":"<<d.feasibleAfter
           <<",\"repair_calls\":"<<d.repairCalls<<",\"repair_success\":"<<d.repairSuccess
           <<",\"overweight_route_observations\":"<<d.overweightRoutes<<",\"type_repairable_route_observations\":"<<d.typeRepairableRoutes
           <<",\"type_changes\":"<<d.typeChanges<<",\"type_repairs\":"<<d.typeRepairs
           <<",\"four_order_candidate_rejects\":"<<d.fourOrderRejects<<",\"packing_candidate_rejects\":"<<d.packingRejects
           <<",\"registrations\":"<<d.registrations<<",\"feasible_registrations\":"<<d.feasibleRegistrations<<'}';}
    out<<"],\"incumbents\":[";first=true;
    for(auto const& e:p.industrialDiagnostics->incumbents){if(!first)out<<',';first=false;
        out<<"{\"level\":"<<e.level<<",\"penalty\":"<<e.penalty<<",\"cost\":"<<e.cost<<'}';}
    out<<"],\"decompositions\":[";first=true;
    for(auto const& e:p.industrialDiagnostics->decompositions){if(!first)out<<',';first=false;
        out<<"{\"level\":"<<e.level<<",\"size\":"<<e.size<<",\"seconds\":"<<e.seconds<<",\"before\":"<<e.before<<",\"after\":"<<e.after<<'}';}
    out<<"]},\n";
}
enum class SantiniPenaltyScale { MonetaryRate, ArchiveDistance };
inline genvrp::Params make_santini_data(HgsRouteEvaluator& eval,MdsCoordinates const& mds,unsigned seed,
                                      SantiniPenaltyScale scale=SantiniPenaltyScale::MonetaryRate) {
    auto const& d=eval.data();if(d.customers.empty()) throw std::runtime_error("Santini needs clients");
    auto p=genvrp::Params::emptyIndustrial();SantiniPaperProfile paper;
    p.industrialVehicleCount=int(d.vehicles.size());
    p.industrialDiagnostics=std::make_shared<genvrp::Params::IndustrialDiagnostics>();
    p.seed=seed;p.ga.timeoutSec=paper.root_seconds;
    p.ga.maxIter=std::numeric_limits<int>::max();p.ga.maxIterNonProd=20000;
    p.deco.type=genvrp::Params::BarycentreClustering;p.deco.eliteFraction=paper.elite_fraction;
    p.deco.decompositionIters=paper.decomposition_interval;p.deco.targetMaxSpCustomers=paper.target_subproblem_size;
    p.deco.spMaxIter=paper.child_generations;p.deco.spMaxIterNonProd=std::numeric_limits<int>::max();p.deco.warmStart=false;
    p.data.nbClients=int(d.customers.size());p.data.nbVehicles=p.data.nbClients;
    p.data.vehicleCapacity=0;for(auto const& v:d.vehicles)p.data.vehicleCapacity=std::max(p.data.vehicleCapacity,v.capacity);
    p.data.durationLimit=1e30;p.data.isDurationConstraint=false;p.data.isRoundingInteger=false;
    auto depot=d.customers.front().start;auto [dx,dy]=mds.cities.at(depot);
    p.data.cli.push_back({dx,dy,0,0,0,0});
    p.data.totalDemand=0;p.data.maxDemand=0;p.data.maxDist=0;
    for(size_t i=0;i<d.customers.size();++i) {
        auto const& c=d.customers[i];if(c.start!=depot)throw std::runtime_error("multiple depots unsupported");
        auto [x,y]=mds.cities.at(c.end);
        int angle=int(32768.*std::atan2(y-dy,x-dx)/3.14159265358979323846);
        p.data.cli.push_back({x,y,0,c.weight,int(i+1),angle});
        p.data.totalDemand+=c.weight;p.data.maxDemand=std::max(p.data.maxDemand,c.weight);
    }
    p.data.lbVehicles=int(std::ceil(p.data.totalDemand/p.data.vehicleCapacity));
    p.data.timeCost.assign(p.data.nbClients+1,std::vector<double>(p.data.nbClients+1));
    auto city=[&](int i)->std::string const& {return i?d.customers[i-1].end:depot;};
    for(int i=0;i<=p.data.nbClients;++i)for(int j=0;j<=p.data.nbClients;++j) {
        double distance=distance_of(d,city(i),city(j));if(!std::isfinite(distance))throw std::runtime_error("missing routing distance");
        p.data.timeCost[i][j]=distance;p.data.maxDist=std::max(p.data.maxDist,distance);
    }
    p.setupDataCorrelatedVertices();
    p.ga.penaltyCapacity=std::max(.01,std::min(1000.0,p.data.maxDist/p.data.maxDemand));
    if(scale==SantiniPenaltyScale::MonetaryRate) {
        // Archive CVRP uses distance/weight. Convert its reference scale to
        // money/weight using the largest actual distance rate. This is an
        // industrial initialisation convention, NOT a paper parameter. The
        // adaptive updates and probabilistic tenfold repair stay unchanged.
        double rate=0;for(auto const& v:d.vehicles)rate=std::max(rate,v.distance_cost);
        if(!std::isfinite(rate) || rate<=0)throw std::runtime_error("invalid monetary penalty rate");
        p.ga.penaltyCapacity=std::max(.01,std::min(1000.0,p.ga.penaltyCapacity*rate));
    }
    p.industrialRoute=[&eval](std::vector<int> const& visits,double penalty,int fixed)->genvrp::Params::IndustrialRouteResult {
        if(visits.empty())return {0,0,fixed<0?0:fixed};
        std::vector<int> orders;for(int c:visits)orders.push_back(c-1);
        genvrp::Params::IndustrialRouteResult best;
        for(int t=0;t<int(eval.data().vehicles.size());++t) if(fixed<0||t==fixed) {
            auto value=eval(orders,t);
            if(value.hard_feasible && value.penalised(penalty)<best.penalised(penalty))best={value.base_cost,value.excess_weight,t};
        }
        return best;
    };
    return p;
}
inline std::unique_ptr<genvrp::Individual> santini_feasible_root_seed(genvrp::Params& params,HgsRouteEvaluator& eval) {
    auto seed=std::make_unique<genvrp::Individual>(&params);
    seed->routes.assign(params.data.nbVehicles,{});
    seed->industrialTypes.assign(params.data.nbVehicles,-1);
    seed->giantTour.resize(params.data.nbClients);
    std::iota(seed->giantTour.begin(),seed->giantTour.end(),1);
    for(int c=1;c<=params.data.nbClients;++c) {
        seed->routes[c-1].push_back(c);
        double best=INF;
        for(int type=0;type<int(eval.data().vehicles.size());++type) {
            auto value=eval({c-1},type);
            if(value.hard_feasible && value.excess_weight<=EPS && value.base_cost<best) {
                best=value.base_cost;seed->industrialTypes[c-1]=type;
            }
        }
        if(seed->industrialTypes[c-1]<0)
            throw std::runtime_error("Santini input contains an order infeasible on every vehicle: "+std::to_string(c-1));
    }
    seed->evaluateCompleteCost();
    if(!seed->isFeasible)throw std::runtime_error("Santini feasible root seed construction failed");
    return seed;
}
inline Solution from_santini(genvrp::Individual const& individual,HgsRouteEvaluator& eval) {
    if(!individual.isFeasible)throw std::runtime_error("Santini stopped without feasible incumbent");
    Solution out;out.cost=0;
    for(size_t r=0;r<individual.routes.size();++r)if(!individual.routes[r].empty()) {
        std::vector<int> orders;for(int c:individual.routes[r])orders.push_back(c-1);
        int type=individual.industrialTypes.at(r);auto value=eval(orders,type);
        if(!value.hard_feasible||value.excess_weight>1e-5)throw std::runtime_error("invalid Santini final route");
        out.routes.push_back({orders,type,value.base_cost});out.cost+=value.base_cost;
    }
    std::string error;if(!validate(eval.data(),out,&error))throw std::runtime_error(error);return out;
}
} // namespace modern
