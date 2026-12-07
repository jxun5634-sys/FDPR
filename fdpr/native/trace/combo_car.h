#pragma once
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#include <cstdlib>
#endif
#include "Problems.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <vector>
#include <string>
#include "frozen_plan.h"

namespace combo {
using Layout=std::vector<std::array<int,4>>;
using PackFn=int(*)(const int*,int,int,const int*,int,int,int*,uint64_t*);
struct Runtime {
    PackFn pack=nullptr;
    Runtime() {
#ifdef _WIN32
        wchar_t base[32768];
        DWORD count=GetEnvironmentVariableW(L"MSHPRP_COMBO_DIR",base,32768);
        if(!count||count>=32768) throw std::runtime_error("MSHPRP_COMBO_DIR is required");
        const std::wstring root(base);
        auto load=[&](const wchar_t* rel) {
            HMODULE m=LoadLibraryExW((root+rel).c_str(),nullptr,LOAD_WITH_ALTERED_SEARCH_PATH);
            if(!m) throw std::runtime_error("Cannot load frozen combination dependency");
            return m;
        };
        auto core=load(L"/need1_tail_20260915/sweep.dll");
        auto adapt=load(L"/native_goal_20260915/shared_only_adapt.dll");
        auto rect=load(L"/need1_audit_20260915/need1_maxrects.dll");
        auto configure=reinterpret_cast<void(*)(void*,void*)>(GetProcAddress(core,"configure"));
        pack=reinterpret_cast<PackFn>(GetProcAddress(core,"schedule_refit_pack"));
        auto a=GetProcAddress(adapt,"fast_pack"),b=GetProcAddress(rect,"fast_pack");
#else
        const char* base=std::getenv("MSHPRP_COMBO_DIR");
        if(!base)throw std::runtime_error("MSHPRP_COMBO_DIR is required");
        const std::string root(base);
        auto load=[&](const char* rel){
            void* m=dlopen((root+rel).c_str(),RTLD_NOW|RTLD_LOCAL);
            if(!m)throw std::runtime_error(dlerror());return m;
        };
        auto core=load("/need1_tail_20260915/sweep.so");
        auto adapt=load("/native_goal_20260915/shared_only_adapt.so");
        auto rect=load("/need1_audit_20260915/need1_maxrects.so");
        auto configure=reinterpret_cast<void(*)(void*,void*)>(dlsym(core,"configure"));
        pack=reinterpret_cast<PackFn>(dlsym(core,"schedule_refit_pack"));
        auto a=dlsym(adapt,"fast_pack"),b=dlsym(rect,"fast_pack");
#endif
        if(!configure||!pack||!a||!b) throw std::runtime_error("Packing ABI missing");
        configure(reinterpret_cast<void*>(a),reinterpret_cast<void*>(b));
    }
};
inline int cm(double value) {
    double scaled=value*100.0;
    int nominal=static_cast<int>(std::llround(scaled));
    // Recover checked nominal centimeters from existing float32 metre storage.
    // CSV preflight separately requires exact centimeter data; never silently grid-round.
    if(!std::isfinite(value)||nominal<1||nominal>4096||std::abs(scaled-nominal)>0.0002)
        throw std::runtime_error("Packing requires nominal integer centimeters in 1..4096");
    return nominal;
}
inline bool pack(std::vector<std::array<int,2>> items,int length,int width,Layout& out) {
    if(items.empty()||items.size()>256||length<1||width<1||length>4096||width>4096)
        throw std::runtime_error("Unsupported combination input domain");
    for(auto& p:items){if(p[0]<1||p[1]<1||p[0]>4096||p[1]>4096)throw std::runtime_error("Invalid item");if(p[0]>p[1])std::swap(p[0],p[1]);}
    std::sort(items.begin(),items.end());
    std::vector<int> key={length,width};
    for(auto p:items){key.push_back(p[0]);key.push_back(p[1]);}
    struct Entry {bool feasible; Layout layout;};
    // Solver-level, process/thread-local exact-input memoization, as in the prior decoder.
    // The frozen packing kernels have no cross-input answer cache.
    static thread_local std::map<std::vector<int>,Entry> cache;
    auto hit=cache.find(key);
    if(hit!=cache.end()){out=hit->second.layout;return hit->second.feasible;}
    static Runtime runtime;
    std::vector<int> raw(items.size()*4);
    uint64_t ns=0;
    int flag=runtime.pack(kPlan,static_cast<int>(std::size(kPlan)),static_cast<int>(items.size()),key.data()+2,length,width,raw.data(),&ns);
    if(flag!=0&&flag!=1)throw std::runtime_error("Packing native error");
    out.clear();
    if(flag){
        std::vector<std::array<int,2>> placed_dimensions;
        for(size_t i=0;i<items.size();++i){
            std::array<int,4> p={raw[4*i],raw[4*i+1],raw[4*i+2],raw[4*i+3]};
            if(p[0]<0||p[1]<0||p[2]<=0||p[3]<=0||p[0]+p[2]>length||p[1]+p[3]>width)
                throw std::runtime_error("Invalid native packing certificate");
            for(auto q:out)if(p[0]<q[0]+q[2]&&q[0]<p[0]+p[2]&&p[1]<q[1]+q[3]&&q[1]<p[1]+p[3])
                throw std::runtime_error("Native certificate overlap");
            out.push_back(p);
            placed_dimensions.push_back({std::min(p[2],p[3]),std::max(p[2],p[3])});
        }
        std::sort(placed_dimensions.begin(),placed_dimensions.end());
        if(placed_dimensions!=items)throw std::runtime_error("Native certificate item multiset mismatch");
    }
    if(cache.size()>=32768)cache.clear();
    cache.emplace(std::move(key),Entry{flag==1,out});return flag==1;
}
}

inline bool ComboRepack(const std::vector<orderdata>& manifest,const cartype& target,car& result){
    if(manifest.empty())return false;
    std::vector<std::array<int,2>> items;
    double weight=0;int area=0;
    for(const auto& item:manifest){
        int q=item.tuo_last_packed>0?item.tuo_last_packed:item.tuonum;
        if(q<=0)return false;
        int l=combo::cm(item.lengthpertuo),w=combo::cm(item.widthpertuo);
        weight+=item.weight_last_packed>0?item.weight_last_packed:q*static_cast<double>(item.weightpertuo);
        for(int i=0;i<q;++i)items.push_back({l,w});area+=q*l*w;
    }
    int L=combo::cm(target.length),W=combo::cm(target.width);
    if(weight>target.maxload+1e-5||area>L*W)return false;
    combo::Layout layout;
    if(!combo::pack(items,L,W,layout))return false;
    result=car(target);result.orderseq=manifest;
    result.thiscapacity.loadleft=static_cast<float>(target.maxload-weight);
    result.thiscapacity.arealeft=static_cast<float>((L*W-area)/10000.0);
    result.CarriedPackagesVec.clear();
    for(const auto& item:manifest)result.CarriedPackagesVec.push_back({item.package_length,item.package_width,item.tuo_last_packed>0?item.tuo_last_packed:item.tuonum});
    // Legacy skyline state is only a conservative envelope; new calls always repack all items.
    std::vector<int> xs={0,W};
    for(auto p:layout){xs.push_back(p[1]);xs.push_back(p[1]+p[3]);}
    std::sort(xs.begin(),xs.end());xs.erase(std::unique(xs.begin(),xs.end()),xs.end());
    result.RealLinesVec.clear();
    for(size_t i=1;i<xs.size();++i){int top=0;for(auto p:layout)if(p[1]<xs[i]&&p[1]+p[3]>xs[i-1])top=std::max(top,p[0]+p[2]);
        result.RealLinesVec.push_back({top/100.0,xs[i-1]/100.0,xs[i]/100.0});}
    result.TempLinesVec=result.RealLinesVec;
    result.FullFlag=OrderCapReached(manifest.size())||std::any_of(manifest.begin(),manifest.end(),[](const orderdata& p){return !p.carshareflag;});
    return true;
}
