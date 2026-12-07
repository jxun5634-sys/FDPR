#pragma once
#include "combo_core.hpp"
namespace unified_combo {
using Layout=std::vector<std::array<double,4>>;
template<class Items> bool pack(const Items& items,double length,double width,Layout& layout){
 std::vector<std::array<int,2>> dims;
 for(const auto& item:items)dims.push_back({combo::cm(item.l),combo::cm(item.w)});
 combo::Layout raw;layout.clear();
 if(dims.empty())return false;
 bool ok=combo::pack(dims,combo::cm(length),combo::cm(width),raw);
 if(ok)for(auto p:raw)layout.push_back({p[1]/100.0,p[0]/100.0,p[3]/100.0,p[2]/100.0});
 return ok;
}
}
