#pragma once
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <stdexcept>
#include <string>

namespace combo {
#include "frozen_plan.h"
static_assert(kPlan[0] == 9003 && std::size(kPlan) == 650, "Expected the full64 schedule");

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
        auto core=load(L"/full64/full64.dll");
        auto adapt=load(L"/native_goal_20260915/shared_only_adapt.dll");
        auto rect=load(L"/need1_audit_20260915/need1_maxrects.dll");
        auto configure=reinterpret_cast<void(*)(void*,void*)>(GetProcAddress(core,"configure"));
        pack=reinterpret_cast<PackFn>(GetProcAddress(core,"full64_uncached_pack"));
        auto a=GetProcAddress(adapt,"fast_pack"),b=GetProcAddress(rect,"fast_pack");
#else
        const char* base=std::getenv("MSHPRP_COMBO_DIR");
        if(!base)throw std::runtime_error("MSHPRP_COMBO_DIR is required");
        const std::string root(base);
        auto load=[&](const char* rel){
            void* m=dlopen((root+rel).c_str(),RTLD_NOW|RTLD_LOCAL);
            if(!m) throw std::runtime_error(dlerror());
            return m;
        };
        auto core=load("/full64/full64.so");
        auto adapt=load("/native_goal_20260915/shared_only_adapt.so");
        auto rect=load("/need1_audit_20260915/need1_maxrects.so");
        auto configure=reinterpret_cast<void(*)(void*,void*)>(dlsym(core,"configure"));
        pack=reinterpret_cast<PackFn>(dlsym(core,"full64_uncached_pack"));
        auto a=dlsym(adapt,"fast_pack"),b=dlsym(rect,"fast_pack");
#endif
        if(!configure||!pack||!a||!b) throw std::runtime_error("Packing ABI missing");
        configure(reinterpret_cast<void*>(a),reinterpret_cast<void*>(b));
    }
};
} // namespace combo
