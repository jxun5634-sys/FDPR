#include "../include/rojas.hpp"
#include "../include/input_checks.hpp"
#include "../../budget_progress.hpp"
static long long started=0,completed=0,total_iterations=0;
static unsigned current_seed=0;
static void report(const char* stage) {
 std::ostringstream out;out<<"\"algorithm\":\"VNS-MS-TABLE\",\"stage\":\""<<stage
 <<"\",\"starts_started\":"<<started<<",\"starts_completed\":"<<completed
 <<",\"total_iterations\":"<<total_iterations<<",\"current_seed\":"<<current_seed
 <<",\"best_cost\":"<<(std::isfinite(eq::best)&&eq::best<1e90?eq::best:0);budget::write(out.str());
}
static int run(int argc,char** argv) {
 if(argc!=5)throw std::runtime_error("vns_multistart ORDERS DIST SEED UNUSED");
 unsigned root=modern::checked_nonnegative_int(argv[3]);
 modern::check_csv_input(argv[1],true);modern::check_csv_input(argv[2],false);
 Data data;if(!load(argv[1],argv[2],data))throw std::runtime_error("invalid data");
 mshprp_packing::bridge.initialize(argv[1],argv[2]);
 eq::set_phase("route_table");double begin=eq::elapsed();
 modern::OpenPathTable table(data,[](){eq::checkpoint();});modern::active_route_table=&table;
 const double table_seconds=eq::elapsed()-begin;
 auto initial=table.nearest_neighbor_orders();const double initialized=eq::elapsed();
 const char* progress_path=std::getenv("EQ_PROGRESS");
 if(progress_path){std::ofstream out(std::filesystem::path(progress_path).parent_path()/"TABLE_TIMING.json");
  out<<std::setprecision(17)<<"{\"table_seconds\":"<<table_seconds<<",\"table_cities\":"<<table.city_count()
  <<",\"table_entries\":"<<table.size()<<",\"initialization_completed_seconds\":"<<initialized<<",\"vns_started_seconds\":"<<initialized<<",\"lkh_invoked\":false}\n";}
 modern::RouteEvaluator evaluator(data);std::mt19937 stream(root^0x6a09e667U);
 for(;;) {
  eq::checkpoint();current_seed=started?stream():root;
  auto permutation=initial;if(started)std::shuffle(permutation.begin(),permutation.end(),stream);
  ++started;eq::set_phase("vns_multistart");report("VNS_RUNNING");
  modern::RojasStats stats;auto result=modern::solve_rojas_from_tour(evaluator,permutation,current_seed,stats);
  ++completed;total_iterations+=stats.iterations;report("START_COMPLETE");
 }
}
int main(int argc,char** argv) {
 try{return run(argc,argv);}catch(const eq::Deadline&){report("DEADLINE");return 0;}
 catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 2;}
}
