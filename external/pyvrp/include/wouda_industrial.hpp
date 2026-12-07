#pragma once
#include "wouda_controller.hpp"
#include "hgs_industrial.hpp"
#include "paper_hgs_profiles.hpp"

namespace modern {
inline pyvrp::ProblemData make_wouda_data(HgsRouteEvaluator& eval,MdsCoordinates const& mds) {
    auto const& d=eval.data();
    if(d.customers.empty()) throw std::runtime_error("HGS requires clients");
    auto depot=d.customers.front().start;
    auto [x,y]=mds.cities.at(depot);
    std::vector<pyvrp::ProblemData::Client> clients;clients.emplace_back(x,y);
    for(auto const& c:d.customers) {
        if(c.start!=depot) throw std::runtime_error("multiple depots unsupported");
        auto [cx,cy]=mds.cities.at(c.end);clients.emplace_back(cx,cy,c.weight);
    }
    std::vector<pyvrp::ProblemData::VehicleType> types;
    for(auto const& v:d.vehicles) types.push_back({v.capacity,d.customers.size(),0});
    pyvrp::Matrix<pyvrp::Distance> matrix(clients.size(),clients.size());
    pyvrp::Matrix<pyvrp::Duration> duration(clients.size(),clients.size());
    auto city=[&](size_t i)->std::string const& {return i?d.customers[i-1].end:depot;};
    for(size_t i=0;i<clients.size();++i) for(size_t j=0;j<clients.size();++j) {
        matrix(i,j)=distance_of(d,city(i),city(j));duration(i,j)=0;
    }
    pyvrp::ProblemData data(clients,types,matrix,duration);
    data.industrialRouteCost=[&eval](std::vector<int> const& clients,size_t type)->pyvrp::Distance {
        std::vector<int> orders;for(int c:clients) orders.push_back(c-1);
        auto value=eval(orders,int(type));return value.hard_feasible?value.base_cost:INF;
    };
    return data;
}
inline Solution from_wouda(pyvrp::Solution const& source,HgsRouteEvaluator& eval) {
    if(!source.isFeasible()) throw std::runtime_error("HGS stopped without a feasible incumbent");
    Solution target;target.cost=0;
    for(auto const& r:source.getRoutes()) {
        std::vector<int> orders;for(int c:r) orders.push_back(c-1);
        auto value=eval(orders,int(r.vehicleType()));
        if(!value.hard_feasible||value.excess_weight>0) throw std::runtime_error("HGS final route infeasible");
        target.routes.push_back({orders,int(r.vehicleType()),value.base_cost});target.cost+=value.base_cost;
    }
    std::string error;if(!validate(eval.data(),target,&error)) throw std::runtime_error(error);
    return target;
}
} // namespace modern
