#pragma once
#include "combo_core.hpp"
#ifdef FDPR_TRACK_PACKING
#include <cstdio>
#include <chrono>
#endif

namespace unified_combo {
#ifdef FDPR_TRACK_PACKING
// The launcher records CLOCK_MONOTONIC before spawning the solver on Linux.
inline std::chrono::steady_clock::time_point start(){
 const char* t=std::getenv("EQ_STARTED");
 if(!t || !std::getenv("FDPR_FIXED_SUBORDERS") || std::string(std::getenv("FDPR_FIXED_SUBORDERS"))!="1")
    throw std::runtime_error("Requires fixed FDPR inputs and common budget clock");
 return std::chrono::steady_clock::time_point(std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(std::stod(t))));
}
// A failed heuristic is recorded as unknown, separate from an exact area rejection.
struct Calls {
 unsigned long long queries=0,packed=0,unknown=0,area=0;
 ~Calls(){std::fprintf(stderr,"COMBO %llu %llu %llu %llu\n",queries,packed,unknown,area);}
};
inline Calls calls;
#endif

using Layout=std::vector<std::array<double,4>>;
template<class Items> bool pack(const Items& items,double length,double width,Layout& layout){
 std::vector<std::array<int,2>> dims;
 for(const auto& item:items)dims.push_back({combo::cm(item.l),combo::cm(item.w)});
 combo::Layout raw;layout.clear();
#ifdef FDPR_TRACK_PACKING
 if(dims.empty())throw std::logic_error("Empty load");
 ++calls.queries;
 long long area=0; for(auto a:dims) area+=1LL*a[0]*a[1];
 if(area>1LL*combo::cm(length)*combo::cm(width)){++calls.area;return false;}
#else
 if(dims.empty())return false;
#endif
 bool ok=combo::pack(dims,combo::cm(length),combo::cm(width),raw);
#ifdef FDPR_TRACK_PACKING
 if(ok)++calls.packed;else ++calls.unknown;
#endif
 if(ok)for(auto p:raw)layout.push_back({p[1]/100.0,p[0]/100.0,p[3]/100.0,p[2]/100.0});
 return ok;
}
}
