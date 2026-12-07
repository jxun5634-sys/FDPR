#include "../include/wouda_industrial.hpp"
#include "../include/input_checks.hpp"
#include <filesystem>
static std::string quoted(std::string const& s) {
    std::string out="\"";for(unsigned char c:s) {
        if(c=='\\'||c=='"') {out+='\\';out+=char(c);}
        else if(c<32) {const char* hex="0123456789abcdef";out+="\\u00";out+=hex[c>>4];out+=hex[c&15];}
        else out+=char(c);
    }return out+'"';
}
int native_main(int argc,char** argv) {try {
    if(argc<3) throw std::runtime_error("wouda_hgs ORDERS DIST --single-thread-score S [--mds-distance COMPLETE_ORIGINAL_CSV] [--seed 42] [--take N] [--output FILE]; S must have verified provenance");
    double score=0;int take=0;unsigned seed=42;std::filesystem::path output;std::string geometry_path;
    for(int i=3;i<argc;i+=2) {
        if(i+1==argc) throw std::runtime_error("option lacks value");
        std::string name=argv[i],value=argv[i+1];
        if(name=="--single-thread-score") {size_t used=0;score=std::stod(value,&used);if(used!=value.size()) throw std::runtime_error("invalid score");}
        else if(name=="--seed") seed=modern::checked_nonnegative_int(value);
        else if(name=="--take") take=modern::checked_nonnegative_int(value);
        else if(name=="--output") output=std::filesystem::u8path(value);
        else if(name=="--mds-distance") geometry_path=value;
        else throw std::runtime_error("unknown/non-paper override: "+name);
    }
    modern::WoudaPaperProfile profile;
    profile.seconds(1,score); // Fail before work when hardware input is absent.
    auto start=modern::Clock::now();
    modern::check_csv_input(argv[1],true);modern::check_csv_input(argv[2],false);
    Data data;if(!load(argv[1],argv[2],data)||data.customers.empty()) throw std::runtime_error("empty/invalid data");
    if(take>0 && take<int(data.customers.size())) data.customers.resize(take);
    std::set<std::string> ids;for(auto const& c:data.customers) if(!ids.insert(c.id).second) throw std::runtime_error("duplicate order ID");
    modern::HgsRouteEvaluator eval(data);Data geometry;
    if(geometry_path.empty()) geometry.distances=data.distances;
    else {
        modern::check_csv_input(geometry_path.c_str(),false);
        if(!load(argv[1],geometry_path.c_str(),geometry)) throw std::runtime_error("invalid MDS source");
        for(auto const& [pair,value]:geometry.distances) {
            auto found=data.distances.find(pair);
            if(found!=data.distances.end() && std::abs(found->second-value)>1e-5)
                throw std::runtime_error("MDS source disagrees with existing distance");
        }
    }
    mshprp_packing::bridge.initialize(argv[1],argv[2]);
    auto mds=modern::industrial_mds(geometry);
    auto native=modern::make_wouda_data(eval,mds);
    double limit=eq::enabled?eq::seconds:profile.seconds(int(data.customers.size()),score);eq::set_phase("hgs_initialization_and_search");
    modern::wouda::Stats stats;
    auto best=modern::wouda::run(native,seed,[limit](size_t,double elapsed){return elapsed>=limit;},stats);
    auto result=modern::from_wouda(best,eval);
    std::ostringstream json;json<<std::setprecision(15);
    json<<"{\n\"algorithm\":\"Wouda2024-CVRP-HGS-Combo\",\n\"paper_fidelity_complete\":false,\n"
        <<"\"native_archive_commit\":\"3c4679e3471461f8f0d07af741daaeecdd71e578\",\n"
        <<"\"profile\":\"paper archive configs/cvrp.toml\",\n"
        <<"\"weight_constraint\":\"adaptive soft penalty and repair; final hard\",\n"
        <<"\"packing_and_four_orders\":\"hard throughout search\",\n"
        <<"\"geometry\":\"existing MDS convention; original matrix for costs and granular neighbours\",\n"
        <<"\"mds_distance_input\":"<<quoted(geometry_path.empty()?std::string(argv[2]):geometry_path)<<",\n"
        <<"\"mds_city_count\":"<<mds.cities.size()<<",\n"
        <<"\"adaptation_version\":\"V18-canonical-unlimited-fleet-initialisation\",\n"
        <<"\"initialisation\":\"archive random permutation/formula with effective slots capped at n; original type-block assignment then industrial hard repair at penalty20\",\n"
        <<"\"type_search\":\"industrial independent reselection before/after native LS; not a paper operator\",\n"
        <<"\"score_provenance\":\"explicit caller input; not a measurement performed by this executable\",\n"
        <<"\"single_thread_score\":"<<score<<",\n\"time_limit_seconds\":"<<limit
        <<",\n\"stopping\":\"paper n*2.4*2183/S; check after complete GA iteration; 20000 nonimproving triggers restart\""
        <<",\n\"seed\":"<<seed<<",\n\"subset_take\":"<<take<<",\n\"n_orders\":"<<data.customers.size()
        <<",\n\"cost\":"<<result.cost<<",\n\"validated\":true"
        <<",\n\"iterations\":"<<stats.iterations<<",\n\"restarts\":"<<stats.restarts
        <<",\n\"repairs\":"<<stats.repairs<<",\n\"repaired_feasible\":"<<stats.repaired_feasible
        <<",\n\"overweight_children\":"<<stats.overweight_children<<",\n\"registrations\":"<<stats.registrations
        <<",\n\"penalty_updates\":"<<stats.penalty_updates<<",\n\"ga_runtime_seconds\":"<<stats.runtime_seconds
        <<",\n\"stop_elapsed_seconds\":"<<stats.stop_elapsed_seconds
        <<",\n\"total_seconds\":"<<std::chrono::duration<double>(modern::Clock::now()-start).count()
        <<",\n\"mds_stress\":"<<mds.stress<<",\n\"mds_mean_relative_error\":"<<mds.mean_relative_error
        <<",\n\"mds_max_relative_error\":"<<mds.max_relative_error;
    auto array=[&](char const* name,auto const& values) {json<<",\n\""<<name<<"\":[";for(size_t i=0;i<values.size();++i) {if(i)json<<',';json<<values[i];}json<<']';};
    array("penalties",stats.penalties);array("incumbent_costs",stats.incumbent_costs);
    json<<",\n\"routes\":[";
    for(size_t r=0;r<result.routes.size();++r) {
        if(r)json<<',';auto const& route=result.routes[r];json<<"{\"vehicle_index\":"<<route.vehicle<<",\"cost\":"<<route.cost<<",\"orders\":[";
        for(size_t i=0;i<route.orders.size();++i) {if(i)json<<',';json<<route.orders[i];}json<<"]}";
    }
    json<<"],\n\"fixed_input\":[";
    for(size_t i=0;i<data.customers.size();++i) {
        if(i)json<<',';auto const& o=data.customers[i];
        json<<"{\"index\":"<<i<<",\"id\":"<<quoted(o.id)<<",\"quantity\":"<<o.items.size()
            <<",\"weight\":"<<o.weight<<",\"length\":"<<o.items.front().l<<",\"width\":"<<o.items.front().w<<'}';
    }
    json<<"]\n}\n";
    if(output.empty()) std::cout<<json.str();
    else {
        if(!output.parent_path().empty()) std::filesystem::create_directories(output.parent_path());
        std::ofstream file(output);file<<json.str();if(!file) throw std::runtime_error("cannot write result");
        std::cout<<"cost="<<result.cost<<" iterations="<<stats.iterations<<" seconds="<<stats.stop_elapsed_seconds<<'\n';
    }
}catch(std::exception const& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 2;}
return 0;
}

int main(int argc,char** argv){
  try {int code=native_main(argc,argv);
    eq::emit(std::string("{\"event\":\"stop\",\"reason\":\"")+(eq::expired()?"deadline":code?"error":"native_stop")+"\"}");return eq::expired()?0:code;
  }catch(eq::Deadline const&){return 0;}
}
