
#pragma once
#include <cstdint>
#ifdef FDPR_NATIVE_PROFILE
#include <chrono>
#include <cstdio>
namespace fdpr_profile {
inline uint64_t duration[13]{},calls[13]{};
inline uint64_t now(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
inline void lap(int slot,uint64_t& previous){uint64_t current=now();duration[slot]+=current-previous;++calls[slot];previous=current;}
struct Timer{int slot;uint64_t began;explicit Timer(int s):slot(s),began(now()){}~Timer(){duration[slot]+=now()-began;++calls[slot];}};
struct Reporter{~Reporter(){
 const char* labels[]={"evaluate","setup","select","open_candidates","numeric_candidates","heap_with_packing","joint_repack","eligibility_update","finalize","early_canonical","early_cached_failure","early_cached_success","early_cache_miss"};
 std::fprintf(stderr,"FDPR_PHASE_PROFILE {");
 for(int i=0;i<13;++i)std::fprintf(stderr,"%s\"%s\":{\"ns\":%llu,\"calls\":%llu}",i?",":"",labels[i],static_cast<unsigned long long>(duration[i]),static_cast<unsigned long long>(calls[i]));
 std::fprintf(stderr,"}\n");
}};
inline Reporter reporter;
}
#else
namespace fdpr_profile {
inline uint64_t now(){return 0;}
inline void lap(int,uint64_t&){}
struct Timer{explicit Timer(int){}};
}
#endif
