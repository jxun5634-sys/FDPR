#include "../include/ils_cycle.hpp"
#include "../include/input_checks.hpp"
static int run(int argc,char** argv) {
 if(argc!=5)throw std::runtime_error("ils_cycle ORDERS DIST SEED UNUSED");
 modern::RomeroOptions options;options.seed=modern::checked_nonnegative_int(argv[3]);
 options.ls_moves=45;options.partition_ls_moves=45;options.partition_capacity=45;options.pool_percentile=.5;
 modern::check_csv_input(argv[1],true);modern::check_csv_input(argv[2],false);
 Data data;if(!load(argv[1],argv[2],data))throw std::runtime_error("invalid data");
 mshprp_packing::bridge.initialize(argv[1],argv[2]);modern::RouteEvaluator eval(data);
 modern::run_ils_cycles(eval,options);return 0;
}
int main(int argc,char** argv) {
 try{return run(argc,argv);}catch(const eq::Deadline&){modern::cycle_report("DEADLINE");return 0;}
 catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 2;}
}
