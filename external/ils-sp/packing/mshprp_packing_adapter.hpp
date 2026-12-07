#pragma once
#include "combo_items.hpp"
// Industrial fixed-suborder geometry is read from the active dataset itself.
// This remains valid for reindexed Romero subproblems and duplicate raw order IDs.
namespace mshprp_packing {
struct Bridge {
 bool initialized=false;
 void initialize(const char*,const char*){if(initialized)throw std::runtime_error("Already initialized"); initialized=true;}
 template<class Dataset>bool evaluate(const Dataset& data,const std::vector<int>& orders,int vehicle){
  eq::checkpoint();if(!initialized)throw std::runtime_error("Combo bridge not initialized");
  std::vector<std::array<int,2>> dims;
  for(int i:orders)for(const auto& item:data.customers.at(i).items)dims.push_back({combo::cm(item.l),combo::cm(item.w)});
  if(dims.empty())return false;
  const auto& v=data.vehicles.at(vehicle);combo::Layout layout;
  return combo::pack(dims,combo::cm(v.length),combo::cm(v.width),layout);
 }
};
inline Bridge bridge;
}
