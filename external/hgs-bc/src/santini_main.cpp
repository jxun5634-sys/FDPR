#include "../include/santini_industrial.hpp"
#include "../include/input_checks.hpp"
#include <filesystem>
static std::string quoted(std::string const& s) {
    std::string out="\"";for(unsigned char c:s) {
        if(c=='\\'||c=='"'){out+='\\';out+=char(c);}
        else if(c<32){const char* hex="0123456789abcdef";out+="\\u00";out+=hex[c>>4];out+=hex[c&15];}
        else out+=char(c);
    }return out+'"';
}
int native_main(int argc,char** argv){try {
    if(argc<3)throw std::runtime_error("santini_hgs ORDERS DIST [--mds-distance COMPLETE_ORIGINAL_CSV] [--seed 42] [--take N] [--output FILE]; fixed paper root1200s/child1000generations");
    unsigned seed=42;int take=0;std::string geometry_path;std::filesystem::path output;
    for(int i=3;i<argc;i+=2){
        if(i+1==argc)throw std::runtime_error("option lacks value");
        std::string name=argv[i],value=argv[i+1];
        if(name=="--seed")seed=modern::checked_nonnegative_int(value);
        else if(name=="--take")take=modern::checked_nonnegative_int(value);
        else if(name=="--output")output=std::filesystem::u8path(value);
        else if(name=="--mds-distance")geometry_path=value;
        else throw std::runtime_error("unknown/non-paper override: "+name);
    }
    auto start=modern::Clock::now();modern::check_csv_input(argv[1],true);modern::check_csv_input(argv[2],false);
    Data data;if(!load(argv[1],argv[2],data)||data.customers.empty())throw std::runtime_error("invalid data");
    if(take>0 && take<int(data.customers.size()))data.customers.resize(take);
    std::set<std::string> ids;for(auto const& c:data.customers)if(!ids.insert(c.id).second)throw std::runtime_error("duplicate order ID");
    Data geometry;
    if(geometry_path.empty())geometry.distances=data.distances;
    else {
        modern::check_csv_input(geometry_path.c_str(),false);
        if(!load(argv[1],geometry_path.c_str(),geometry))throw std::runtime_error("invalid MDS source");
        for(auto const& [pair,value]:geometry.distances){auto found=data.distances.find(pair);
            if(found!=data.distances.end() && std::abs(found->second-value)>1e-5)throw std::runtime_error("MDS source disagrees with existing distance");}
    }
    mshprp_packing::bridge.initialize(argv[1],argv[2]);
    auto mds=modern::industrial_mds(geometry);modern::HgsRouteEvaluator eval(data);
    auto params=modern::make_santini_data(eval,mds,seed);std::srand(seed);
    if(eq::enabled){params.ga.timeoutSec=eq::seconds;params.industrialDeadline=std::make_shared<std::chrono::steady_clock::time_point>(eq::deadline);}
    const double initialWeightPenalty=params.ga.penaltyCapacity;
    eq::set_phase("hgs_initialization_and_search");genvrp::Genetic ga(params);ga.addInitialIndividual(modern::santini_feasible_root_seed(params,eval));
    auto initialized=modern::Clock::now();auto best=ga.run();
    if(!best)throw std::runtime_error("empty Santini result");auto result=modern::from_santini(*best,eval);
    std::ostringstream json;json<<std::setprecision(15);
    json<<"{\n";modern::santini_diagnostics_json(json,params);
    json<<"\"algorithm\":\"Santini2023-HGS-BC-Combo\",\n\"paper_fidelity_complete\":false,\n"
        <<"\"native_archive_commit\":\"78340671e48441a8173be6166fc80d7281b44e93\",\n"
        <<"\"time_limit_seconds\":1200,\n\"child_generations\":1000,\n\"child_nonimproving_stop\":null,\n"
        <<"\"target_subproblem_size\":200,\n\"decomposition_interval\":1000,\n\"elite_fraction\":0.1,\n\"warm_start\":false,\n"
        <<"\"stopping\":\"root1200s; child1000 generations subject to root deadline; feasible nonimproving count starts0 and restarts only above20000\",\n"
        <<"\"stagnation_best\":\"best within current restart; reset count0 after diversification (user-approved archive interpretation)\",\n"
        <<"\"decomposition_distance\":\"average original matrix distance between route clients; corrected k-medoids\",\n"
        <<"\"packing_and_four_orders\":\"hard throughout search\",\n\"weight\":\"original adaptive penalty/repair; final hard\",\n"
        <<"\"split_route_bound\":\"max(parent bound, ceil(total weight / largest capacity), minimum hard-feasible count), capped by order count; weight remains soft\",\n"
        <<"\"root_feasible_seed\":\"one order per route via archive addInitialIndividual; industrial feasibility safeguard\",\n"
        <<"\"initial_weight_penalty\":"<<initialWeightPenalty<<",\n"
        <<"\"weight_penalty_initialization\":\"archive reference times maximum actual distance rate, clamped to [0.01,1000]; industrial convention, not paper default\",\n"
        <<"\"mds_distance_input\":"<<quoted(geometry_path.empty()?std::string(argv[2]):geometry_path)<<",\n\"mds_city_count\":"<<mds.cities.size()
        <<",\n\"seed\":"<<seed<<",\n\"subset_take\":"<<take<<",\n\"n_orders\":"<<data.customers.size()
        <<",\n\"cost\":"<<result.cost<<",\n\"validated\":true,\n\"iterations\":"<<params.stats.nMpIterations
        <<",\n\"decomposition_attempts\":"<<params.stats.nMpDecompositions<<",\n\"child_iterations\":"<<params.stats.nSpIterations
        <<",\n\"decomposition_size_gate_skips\":"<<(data.customers.size()<=200?params.stats.nMpDecompositions:0)
        <<",\n\"ga_runtime_seconds\":"<<ga.actualElapsedSeconds()
        <<",\n\"initialization_seconds\":"<<std::chrono::duration<double>(initialized-start).count()
        <<",\n\"total_seconds\":"<<std::chrono::duration<double>(modern::Clock::now()-start).count()
        <<",\n\"final_weight_penalty\":"<<params.ga.penaltyCapacity<<",\n\"restart_generations\":[";
    for(size_t i=0;i<params.stats.mpRestartGenerations.size();++i){if(i)json<<',';json<<params.stats.mpRestartGenerations[i];}
    json<<"],\n\"routes\":[";
    for(size_t r=0;r<result.routes.size();++r){if(r)json<<',';auto const& route=result.routes[r];
        json<<"{\"vehicle_index\":"<<route.vehicle<<",\"cost\":"<<route.cost<<",\"orders\":[";
        for(size_t i=0;i<route.orders.size();++i){if(i)json<<',';json<<route.orders[i];}json<<"]}";}
    json<<"],\n\"fixed_input\":[";
    for(size_t i=0;i<data.customers.size();++i){if(i)json<<',';auto const& o=data.customers[i];
        json<<"{\"index\":"<<i<<",\"id\":"<<quoted(o.id)<<",\"quantity\":"<<o.items.size()<<",\"weight\":"<<o.weight
            <<",\"length\":"<<o.items.front().l<<",\"width\":"<<o.items.front().w<<'}';}
    json<<"]\n}\n";
    if(output.empty())std::cout<<json.str();else{if(!output.parent_path().empty())std::filesystem::create_directories(output.parent_path());
        std::ofstream file(output);file<<json.str();if(!file)throw std::runtime_error("cannot write result");
        std::cout<<"cost="<<result.cost<<" iterations="<<params.stats.nMpIterations<<" seconds="<<ga.actualElapsedSeconds()<<'\n';}
}catch(std::exception const& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 2;}catch(std::string const& e){std::cerr<<"ERROR: "<<e<<'\n';return 2;}
return 0;
}

int main(int argc,char** argv){
  try {int code=native_main(argc,argv);
    eq::emit(std::string("{\"event\":\"stop\",\"reason\":\"")+(eq::expired()?"deadline":code?"error":"native_stop")+"\"}");return eq::expired()?0:code;
  }catch(eq::Deadline const&){return 0;}
}
