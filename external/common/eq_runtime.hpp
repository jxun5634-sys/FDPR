#pragma once
// Enabled only in the isolated equal-budget build. All observations are passive.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif
namespace eq {
using Clock = std::chrono::steady_clock;
using Layout = std::vector<std::array<double,4>>;
struct Route { std::vector<int> orders; int vehicle; Layout layout; };
#ifdef FDPR_TRACK_PACKING
inline const auto start = unified_combo::start();
#elif defined(ILS_BR_ORIGINAL) && !defined(ILS_BR_TEST)
// Same launch clock as the main comparison, without the common packer.
inline const auto start = [] {
    const char* t=std::getenv("EQ_STARTED");
    const char* fixed=std::getenv("FDPR_FIXED_SUBORDERS");
    if (!t || !fixed || std::string(fixed)!="1")
        throw std::runtime_error("Requires fixed FDPR inputs and common budget clock");
    return Clock::time_point(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(std::stod(t))));
}();
#else
inline const auto start = Clock::now();
#endif
inline const double seconds = std::getenv("EQ_SECONDS") ? std::stod(std::getenv("EQ_SECONDS")) : 1e100;
inline const auto deadline = start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(std::min(seconds,1e8)));
inline const std::string directory = std::getenv("EQ_EVENTS") ? std::getenv("EQ_EVENTS") : "";
inline const bool enabled = !directory.empty();
inline volatile std::sig_atomic_t interrupted = 0;
inline double best = std::numeric_limits<double>::infinity();
inline std::string phase = "initialization";
inline size_t serial = 0;
inline int max_orders = 4; // 0 removes cardinality only
inline std::vector<Route> unused;
inline Layout last_layout;
inline std::unordered_map<std::string,Layout> layouts;
inline std::function<void(const std::vector<Route>&,double)> observer;
inline double elapsed() { return std::chrono::duration<double>(Clock::now()-start).count(); }
inline bool expired() { return enabled && (interrupted || Clock::now() >= deadline); }
inline void emit(const std::string& json) {
    if (!enabled) return;
    auto base = std::filesystem::path(directory)/(std::to_string(getpid())+"_"+std::to_string(++serial));
    auto tmp = base; tmp += ".tmp";
    auto dest = base; dest += ".json";
    {std::ofstream f(tmp); f << json << '\n'; f.close(); if(!f) throw std::runtime_error("event write failed");}
    std::filesystem::rename(tmp,dest);
}
struct Deadline : std::runtime_error { Deadline():std::runtime_error("equal budget deadline"){} };
inline void checkpoint() {
    if (expired()) { emit("{\"event\":\"stop\",\"reason\":\"deadline\",\"phase\":\""+phase+"\"}"); throw Deadline(); }
}
inline void signal_handler(int) { interrupted=1; }
struct Install { Install() { if(enabled) {std::signal(SIGTERM,signal_handler); std::signal(SIGINT,signal_handler);} } };
inline Install install;
inline void set_phase(const char* p) { if(enabled) phase=p; }
inline std::string key(std::vector<int> orders,int v) {
    std::sort(orders.begin(),orders.end()); std::string k=std::to_string(v)+":";
    for(int i:orders) k+=std::to_string(i)+","; return k;
}
template<class R> void capture(const R& rs) {
    if(!enabled)return; last_layout.clear();
    for(auto const& r:rs)last_layout.push_back({r.x,r.y,r.w,r.l});
}
template<class Items,class Vehicle> void grid(const Items& items,const Vehicle& v,int direct) {
    if(!enabled)return; bool rotate=direct<int(items.size());
    double w=rotate?items[0].l:items[0].w,l=rotate?items[0].w:items[0].l;
    int columns=int(v.w/w);last_layout.clear();
    for(size_t i=0;i<items.size();++i)last_layout.push_back({(i%columns)*w,(i/columns)*l,w,l});
}
inline void remember(const std::vector<int>& orders,int vehicle) { if(enabled)layouts[key(orders,vehicle)]=last_layout; }
inline Route route(const std::vector<int>& orders,int vehicle,bool certificate=false) {
    return {orders,vehicle,certificate?layouts.at(key(orders,vehicle)):Layout{}};
}
inline void publish(const std::vector<Route>& routes,double cost,size_t n) {
    if(!enabled || !std::isfinite(cost) || cost>=1e90 || cost>=best-1e-8)return;
    checkpoint(); std::vector<int> seen(n);
    for(auto const&r:routes) {
        if(r.orders.empty() || (max_orders>0 && r.orders.size()>size_t(max_orders)) || r.vehicle<0 || r.vehicle>=4)return;
        for(int i:r.orders)if(i<0 || i>=int(n) || seen[i]++)return;
    }
    for(int v:seen)if(v!=1)return;
    std::ostringstream s; s<<std::setprecision(17)<<"{\"event\":\"incumbent\",\"cost\":"<<cost
      <<",\"customers\":"<<n<<",\"phase\":\""<<phase<<"\",\"routes\":[";
    for(size_t j=0;j<routes.size();++j){if(j)s<<',';auto const&r=routes[j];
        s<<"{\"vehicle_index\":"<<r.vehicle<<",\"customers\":[";
        for(size_t k=0;k<r.orders.size();++k){if(k)s<<',';s<<r.orders[k];}s<<']';
        if(!r.layout.empty()){s<<",\"rectangles\":[";for(size_t k=0;k<r.layout.size();++k){if(k)s<<',';auto a=r.layout[k];s<<'['<<a[0]<<','<<a[1]<<','<<a[2]<<','<<a[3]<<']';}s<<']';}
        s<<'}';}
    s<<"],\"solver_elapsed_seconds\":"<<elapsed()<<'}';checkpoint();emit(s.str());best=cost;
}
template<class Q> void observe_modern(const Q& solution,size_t n) {
    if(!enabled || solution.cost>=best-1e-8)return;
    std::vector<Route> rs;for(auto const&r:solution.routes)rs.push_back(route(r.orders,r.vehicle));publish(rs,solution.cost,n);
}
}
