#pragma once
#include "romero.hpp"
#include "../../budget_progress.hpp"
#include <memory>
namespace modern {
struct CycleChild {
 Data data;std::unique_ptr<RouteEvaluator> evaluator;std::vector<int> global;
 std::mt19937 rng;SearchState current;Solution best;Pool pool;std::vector<Column> last_graph;
 RomeroStats stats;long long batches=0;size_t previous_pool=0;
 CycleChild(const Data& all,const std::vector<int>& group,unsigned seed):data(all),global(group),rng(seed) {
  data.customers.clear();for(int i:group)data.customers.push_back(all.customers.at(i));
  evaluator=std::make_unique<RouteEvaluator>(data);
 }
};
inline long long cycle_sp_solves=0,cycle_rounds=0,cycle_ils_iterations=0,cycle_partition_iterations=0,cycle_model_timeouts=0;
inline std::vector<std::unique_ptr<CycleChild>> cycle_children;
inline void cycle_report(const char* stage) {
 std::ostringstream out;out<<std::setprecision(17)<<"\"algorithm\":\"ILS-SP-CYCLE\",\"stage\":\""<<stage
 <<"\",\"completed_sp_cycles\":"<<cycle_sp_solves<<",\"completed_rounds\":"<<cycle_rounds
 <<",\"partition_iterations\":"<<cycle_partition_iterations<<",\"model_timeouts\":"<<cycle_model_timeouts<<",\"ils_iterations\":"<<cycle_ils_iterations<<",\"pool_sizes\":[";
 for(size_t i=0;i<cycle_children.size();++i){if(i)out<<',';out<<cycle_children[i]->pool.columns.size();}
 out<<"],\"pool_monotonic\":true,\"best_cost\":"<<(std::isfinite(eq::best)&&eq::best<1e90?eq::best:0);
 budget::write(out.str());
}
inline std::vector<eq::Route> cycle_cover(int replace=-1,const std::vector<eq::Route>* routes=nullptr) {
 std::vector<eq::Route> answer;
 for(int j=0;j<int(cycle_children.size());++j) {
  auto& child=*cycle_children[j];std::vector<eq::Route> own;
  if(j==replace&&routes)own=*routes;
  else for(const auto& route:child.best.routes)own.push_back(eq::route(route.orders,route.vehicle));
  for(auto route:own){for(int& order:route.orders)order=child.global.at(order);answer.push_back(std::move(route));}
 }
 return answer;
}
inline double cycle_cost(int replace=-1,double cost=0) {
 double total=0;for(int j=0;j<int(cycle_children.size());++j)total+=j==replace?cost:cycle_children[j]->best.cost;return total;
}
inline void cycle_publish(size_t n) {eq::publish(cycle_cover(),cycle_cost(),n);}
inline void cycle_local(SearchState& work,RouteEvaluator& eval,std::mt19937& rng,int moves,RomeroStats& stats) {
 const int n=int(work.permutation.size());++stats.ls_calls;if(n<2)return;
 std::uniform_int_distribution<int> pick(0,n-1);
 for(int move=0;move<moves;++move) {
  eq::checkpoint();int a=pick(rng),b=pick(rng);if(a==b){--move;continue;}if(a>b)std::swap(a,b);
  auto permutation=work.permutation;std::reverse(permutation.begin()+a,permutation.begin()+b+1);
  auto decoded=split(permutation,eval);++stats.ls_evaluations;
  if(decoded.solution.cost<work.decoded.solution.cost)work={std::move(permutation),std::move(decoded)};
 }
}
inline void run_ils_cycles(RouteEvaluator& eval,const RomeroOptions& options) {
 const Data& all=eval.data();const size_t total_orders=all.customers.size();std::mt19937 rng(options.seed);
 // Emit a complete input-derived baseline before costly partition search.
 eq::set_phase("initial_singleton_cover");Solution baseline;baseline.cost=0;
 for(int i=0;i<int(total_orders);++i){eq::checkpoint();auto route=eval.best({i});
  if(!std::isfinite(route.cost))throw std::runtime_error("Input singleton not recognized feasible");
  baseline.routes.push_back(route);baseline.cost+=route.cost;}
 eq::observe_modern(baseline,total_orders);cycle_report("INITIAL_SINGLETON_COVER");
 eq::set_phase("partition_ils");cycle_report("PARTITION_ILS");
 const PartitionDistances partition_distance(all);
 auto partition=partition_split(nearest_neighbor(all),partition_distance,options.partition_capacity);
 auto partition_local=[&](PartitionState& current) {
  const int n=int(current.permutation.size());if(n<2)return;std::uniform_int_distribution<int> pick(0,n-1);
  for(int move=0;move<options.partition_ls_moves;++move){eq::checkpoint();int a=pick(rng),b=pick(rng);if(a==b){--move;continue;}if(a>b)std::swap(a,b);
   auto order=current.permutation;std::reverse(order.begin()+a,order.begin()+b+1);auto trial=partition_split(order,partition_distance,options.partition_capacity);
   if(trial.cost<current.cost)current=std::move(trial);}
 };
 partition_local(partition);
 for(int iteration=0;iteration<paper_ils_iterations(total_orders);++iteration){eq::checkpoint();++cycle_partition_iterations;
  auto trial=partition_split(perturb(partition.permutation,paper_perturb_depth(total_orders),rng),partition_distance,options.partition_capacity);
  partition_local(trial);if(trial.cost<partition.cost)partition=std::move(trial);}
 cycle_report("PARTITION_SEARCH_COMPLETE");
 // Initialize every subproblem before cycling any one of them, so intermediate
 // improvements can always be published as a complete global cover.
 for(const auto& group:partition.groups) {
  auto child=std::make_unique<CycleChild>(all,group,rng());auto& c=*child;
  auto initial=nearest_neighbor(c.data);c.current={initial,split(initial,*c.evaluator)};
  if(!std::isfinite(c.current.decoded.solution.cost))throw std::runtime_error("ILS initial Split failed");
  cycle_local(c.current,*c.evaluator,c.rng,options.ls_moves,c.stats);c.best=c.current.decoded.solution;
  c.last_graph=c.current.decoded.arcs;for(const auto& column:c.last_graph)c.pool.add(column);
  cycle_children.push_back(std::move(child));
 }
 cycle_publish(total_orders);cycle_report("INITIAL_FULL_COVER");
 for(;;) {
  for(size_t j=0;j<cycle_children.size();++j) {
   auto& c=*cycle_children[j];eq::checkpoint();
   eq::observer=[&,j](const std::vector<eq::Route>& routes,double cost){eq::publish(cycle_cover(int(j),&routes),cycle_cost(int(j),cost),total_orders);};
   eq::set_phase("cyclic_ils");cycle_report("ILS_BATCH");
   for(int iteration=0;iteration<paper_ils_iterations(c.data.customers.size());++iteration) {
    eq::checkpoint();auto permutation=perturb(c.current.permutation,paper_perturb_depth(c.data.customers.size()),c.rng);
    SearchState trial{permutation,split(permutation,*c.evaluator)};cycle_local(trial,*c.evaluator,c.rng,options.ls_moves,c.stats);
    for(const auto& column:trial.decoded.arcs)c.pool.add(column);c.last_graph=trial.decoded.arcs;++cycle_ils_iterations;
    if(trial.decoded.solution.cost<c.current.decoded.solution.cost)c.current=std::move(trial);
    if(c.current.decoded.solution.cost<c.best.cost)c.best=c.current.decoded.solution;
   }
   eq::observer=nullptr;eq::set_phase("cyclic_sp");cycle_report("SP");
   auto reduced=reduce_pool(c.pool,c.data,options.pool_percentile,c.last_graph);
   try {
   auto selected=solve_sp(c.data,reduced,c.stats);
   if(selected.cost<c.best.cost){c.best=selected;cycle_publish(total_orders);}
   eq::set_phase("cyclic_refine");cycle_report("REFINE");
   for(auto& route:selected.routes) {
    eq::checkpoint();route=refine_route_ilp(route,*c.evaluator,c.stats.refine_mip_solves,c.stats.refine_evaluations);
    selected.cost=0;for(const auto& r:selected.routes)selected.cost+=r.cost;
    if(selected.cost<c.best.cost){c.best=selected;cycle_publish(total_orders);}
   }
   // Feed the best SP/refinement solution back to the next ILS batch.
   std::vector<int> feedback;for(const auto& route:c.best.routes)feedback.insert(feedback.end(),route.orders.begin(),route.orders.end());
   auto decoded=split(feedback,*c.evaluator);for(const auto& column:decoded.arcs)c.pool.add(column);
   if(decoded.solution.cost<c.current.decoded.solution.cost)c.current={feedback,std::move(decoded)};
   if(c.current.decoded.solution.cost<c.best.cost)c.best=c.current.decoded.solution;
   if(c.pool.columns.size()<c.previous_pool)throw std::runtime_error("persistent pool shrank");
   c.previous_pool=c.pool.columns.size();++c.batches;++cycle_sp_solves;cycle_publish(total_orders);cycle_report("CYCLE_COMPLETE");
   } catch(const ModelTimeLimit&) {
    ++cycle_model_timeouts;eq::observer=nullptr;cycle_report("MODEL_TIME_LIMIT_RETAIN_INCUMBENT");eq::checkpoint();
   }
  }
  ++cycle_rounds;cycle_report("ROUND_COMPLETE");
 }
}
}
