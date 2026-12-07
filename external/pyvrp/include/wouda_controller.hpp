// C++ port of the MIT-licensed paper archive Population.py, PenaltyManager.py,
// GeneticAlgorithm.py, search/LocalSearch.py, neighbourhood.py and SREX wrapper.
// Parameters are from configs/cvrp.toml, not the Python class defaults.
#pragma once
#include "SubPopulation.h"
#include "search/LocalSearch.h"
#include "search/Exchange.h"
#include "search/MoveTwoClientsReversed.h"
#include "search/TwoOpt.h"
#include "search/RelocateStar.h"
#include "search/SwapStar.h"
#include "crossover/crossover.h"
#include "IndustrialRepair.h"
#include <chrono>
#include <memory>
#include <numeric>

namespace modern::wouda {
struct PenaltyManager {
    int load=20, time=0, count=0, load_feasible=0, time_feasible=0;
    size_t updates=0;
    std::vector<int> load_history{20};
    static int adjust(int penalty,int feasible) {
        double diff=.43-feasible/100.0;
        if(-.05<diff && diff<.05) return penalty;
        if(diff>0) return int(std::min(1.25*penalty+1,1000.0));
        return int(std::max(.85*penalty-1,1.0));
    }
    void register_solution(pyvrp::Solution const& s) {
        load_feasible+=!s.hasExcessLoad();time_feasible+=!s.hasTimeWarp();
        if(++count==100) {
            load=adjust(load,load_feasible);time=adjust(time,time_feasible);
            count=load_feasible=time_feasible=0;++updates;load_history.push_back(load);
        }
    }
    pyvrp::CostEvaluator evaluator() const {return {load,time};}
    pyvrp::CostEvaluator booster() const {return {12*load,12*time};}
};
class Population {
    pyvrp::PopulationParams params{25,40,4,5,.1,.5};
    std::unique_ptr<pyvrp::SubPopulation> feasible,infeasible;
    pyvrp::SubPopulation::Item const& tournament(pyvrp::RandomNumberGenerator& rng) {
        auto draw=[&]() -> pyvrp::SubPopulation::Item const& {
            size_t i=rng.randint(feasible->size()+infeasible->size());
            return i<feasible->size()?(*feasible)[i]:(*infeasible)[i-feasible->size()];
        };
        auto const& a=draw();auto const& b=draw();return b.fitness<a.fitness?b:a;
    }
public:
    Population() {clear();}
    void clear() {
        feasible=std::make_unique<pyvrp::SubPopulation>(pyvrp::diversity::brokenPairsDistance,params);
        infeasible=std::make_unique<pyvrp::SubPopulation>(pyvrp::diversity::brokenPairsDistance,params);
    }
    void add(pyvrp::Solution const& s,pyvrp::CostEvaluator const& ce) {
        if(!s.isComplete() || !std::isfinite(double(s.distance())))
            throw std::runtime_error("hard-infeasible/incomplete child entered HGS population");
        (s.isFeasible()?feasible:infeasible)->add(&s,ce);
    }
    std::pair<pyvrp::Solution const*,pyvrp::Solution const*> select(
        pyvrp::RandomNumberGenerator& rng,pyvrp::CostEvaluator const& ce) {
        feasible->updateFitness(ce);infeasible->updateFitness(ce);
        auto* first=tournament(rng).solution;auto* second=tournament(rng).solution;
        double diversity=pyvrp::diversity::brokenPairsDistance(*first,*second);
        for(int tries=1;!(.1<=diversity && diversity<=.5) && tries<=10;++tries) {
            second=tournament(rng).solution;diversity=pyvrp::diversity::brokenPairsDistance(*first,*second);
        }
        return {first,second};
    }
};
inline std::vector<std::vector<int>> neighbours(pyvrp::ProblemData const& data) {
    int n=int(data.numClients());std::vector<std::vector<bool>> adj(n+1,std::vector<bool>(n+1));
    for(int i=1;i<=n;++i) {
        std::vector<int> ids;for(int j=1;j<=n;++j) if(i!=j) ids.push_back(j);
        auto proximity=[&](int j){return std::min(data.dist(i,j),data.dist(j,i));};
        std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return double(proximity(a))<double(proximity(b));});
        for(int k=0;k<std::min(20,n-1);++k) adj[i][ids[k]]=adj[ids[k]][i]=true;
    }
    std::vector<std::vector<int>> result(n+1);
    for(int i=1;i<=n;++i) for(int j=1;j<=n;++j) if(adj[i][j]) result[i].push_back(j);
    return result;
}
class Search {
    pyvrp::ProblemData const& data;
    pyvrp::search::LocalSearch ls;
    using NR=pyvrp::search::LocalSearchOperator<pyvrp::search::Route::Node>;
    using RR=pyvrp::search::LocalSearchOperator<pyvrp::search::Route>;
    std::vector<std::unique_ptr<NR>> nodes;
    std::vector<std::unique_ptr<RR>> routes;
    template<class T> void node(pyvrp::ProblemData const& d) {
        nodes.push_back(std::make_unique<T>(d));ls.addNodeOperator(*nodes.back());
    }
    template<class T> void route(pyvrp::ProblemData const& d) {
        routes.push_back(std::make_unique<T>(d));ls.addRouteOperator(*routes.back());
    }
public:
    explicit Search(pyvrp::ProblemData const& d):data(d),ls(d,neighbours(d)) {
        using namespace pyvrp::search;
        node<Exchange<1,0>>(d);node<Exchange<2,0>>(d);node<Exchange<3,0>>(d);
        node<Exchange<1,1>>(d);node<Exchange<2,1>>(d);node<Exchange<3,1>>(d);
        node<Exchange<2,2>>(d);node<Exchange<3,2>>(d);node<Exchange<3,3>>(d);
        node<MoveTwoClientsReversed>(d);node<TwoOpt>(d);
        route<RelocateStar>(d);route<SwapStar>(d);
    }
    pyvrp::Solution operator()(pyvrp::Solution const& s,pyvrp::CostEvaluator const& ce,pyvrp::RandomNumberGenerator& rng) {
        ls.shuffle(rng);
        auto optimise=[&]() -> pyvrp::Solution {
            if(!data.industrialRouteCost)return ls(s,ce);
            bool changed=false;
            auto current=std::make_unique<pyvrp::Solution>(pyvrp::industrialReselectTypes(data,s,ce,changed));
            do {
                auto searched=ls(*current,ce);
                current=std::make_unique<pyvrp::Solution>(pyvrp::industrialReselectTypes(data,searched,ce,changed));
                // Native LS reloads all caches after a type change.
            }while(changed);
            return *current;
        };
        auto next=optimise();
        if(!next.isComplete() || !std::isfinite(double(next.distance()))) throw std::runtime_error("LS hard constraint failure");
        // Floating point summation may differ at ~1e-10 across route orders.
        if(double(ce.penalisedCost(next))>double(ce.penalisedCost(s))+1e-7*std::max(1.0,double(ce.penalisedCost(s))))
            throw std::runtime_error("LS increased penalised cost");
        return next;
    }
};
inline void observe_timed(pyvrp::Solution const&s,pyvrp::ProblemData const&d){
    if(!eq::enabled || !s.isFeasible() || double(s.distance())>=eq::best-1e-8)return;
    std::vector<eq::Route> rs;for(auto const&r:s.getRoutes()){std::vector<int>ids;for(int i:r)ids.push_back(i-1);rs.push_back(eq::route(ids,int(r.vehicleType())));}
    eq::publish(rs,double(s.distance()),d.numClients());
}
struct Stats {
    size_t iterations=0,restarts=0,repairs=0,repaired_feasible=0,overweight_children=0,registrations=0,penalty_updates=0;
    double runtime_seconds=0,stop_elapsed_seconds=0;
    std::vector<int> penalties;
    std::vector<double> incumbent_costs;
};
// Stop is injected for deterministic unit tests only. The production caller
// supplies the paper MaxRuntime contract and exposes no iteration override.
template<class Stop> pyvrp::Solution run(pyvrp::ProblemData const& data,unsigned seed,Stop&& stop,Stats& stats) {
    pyvrp::RandomNumberGenerator rng(seed);PenaltyManager pm;Population population;Search search(data);
    std::vector<pyvrp::Solution> initial;
    for(int i=0;i<25;++i){initial.emplace_back(data,rng);observe_timed(initial.back(),data);}
    auto best=std::make_unique<pyvrp::Solution>(initial.front());
    for(auto const& s:initial) if(pm.evaluator().cost(s)<pm.evaluator().cost(*best)) best=std::make_unique<pyvrp::Solution>(s);
    auto start=std::chrono::steady_clock::now();size_t no_improvement=1;
    for(auto const& s:initial) population.add(s,pm.evaluator());
    auto stop_start=std::chrono::steady_clock::now();
    auto improve_best=[&](pyvrp::Solution const& s) {observe_timed(s,data);
        if(pm.evaluator().cost(s)<pm.evaluator().cost(*best)) {best=std::make_unique<pyvrp::Solution>(s);stats.incumbent_costs.push_back(double(s.distance()));}
    };
    auto register_child=[&](pyvrp::Solution const& s) {
        population.add(s,pm.evaluator());pm.register_solution(s);++stats.registrations;
    };
    while(true) {eq::checkpoint();
        stats.stop_elapsed_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-stop_start).count();
        if(stop(stats.iterations,stats.stop_elapsed_seconds)) break;
        ++stats.iterations;
        if(no_improvement==20000) {
            no_improvement=1;++stats.restarts;population.clear();
            for(auto const& s:initial) population.add(s,pm.evaluator());
        }
        auto current=pm.evaluator().cost(*best);auto parents=population.select(rng,pm.evaluator());
        size_t a=rng.randint(parents.first->numRoutes());
        size_t b=a<parents.second->numRoutes()?a:0;
        size_t count=rng.randint(std::min(parents.first->numRoutes(),parents.second->numRoutes()))+1;
        auto offspring=pyvrp::crossover::selectiveRouteExchange(parents,data,pm.evaluator(),{a,b},count);
        auto child=search(offspring,pm.evaluator(),rng);
        stats.overweight_children+=child.hasExcessLoad();register_child(child);improve_best(child);
        if(!child.isFeasible() && rng.rand<double>()<.5) {
            ++stats.repairs;auto repaired=search(child,pm.booster(),rng);
            if(repaired.isFeasible()) {++stats.repaired_feasible;register_child(repaired);}
            improve_best(repaired);
        }
        if(pm.evaluator().cost(*best)<current) no_improvement=1;else ++no_improvement;
    }
    stats.runtime_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    stats.penalty_updates=pm.updates;stats.penalties=pm.load_history;
    return *best;
}
} // namespace modern::wouda
