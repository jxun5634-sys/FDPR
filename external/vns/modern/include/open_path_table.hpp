#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <vector>

namespace modern {
// Dense combinatorial indexing: every distinct destination set of size <=4.
// Distances are directed and routes start at the depot without returning to it.
class OpenPathTable {
    struct Entry {
        double distance=std::numeric_limits<double>::infinity();
        std::array<uint16_t,4> sequence{};
    };
    const Data* data_;
    std::vector<std::string> cities_;
    std::vector<int> order_city_;
    std::vector<std::vector<double>> distance_;
    std::vector<double> from_depot_;
    std::vector<std::array<size_t,5>> choose_;
    std::array<size_t,5> offset_{};
    std::vector<Entry> entries_;
    size_t rank(const std::array<int,4>& ids,int n) const {
        size_t out=offset_[n];
        for(int i=0;i<n;++i)out+=choose_[ids[i]][i+1];
        return out;
    }
    std::pair<std::array<int,4>,int> destinations(const std::vector<int>& orders) const {
        if(orders.empty()||orders.size()>4)throw std::runtime_error("route table requires1..4 orders");
        std::array<int,4> ids{};int n=0;
        for(int i:orders)ids[n++]=order_city_.at(i);
        std::sort(ids.begin(),ids.begin()+n);
        n=int(std::unique(ids.begin(),ids.begin()+n)-ids.begin());
        return {ids,n};
    }
public:
    explicit OpenPathTable(const Data& data,std::function<void()> checkpoint={}) : data_(&data) {
        if(data.customers.empty())throw std::runtime_error("empty table input");
        std::set<std::string> destinations;
        for(const auto& order:data.customers)destinations.insert(order.end);
        cities_.assign(destinations.begin(),destinations.end());
        const int n=int(cities_.size());
        if(n>65535)throw std::runtime_error("too many table destinations");
        std::map<std::string,int> index;
        for(int i=0;i<n;++i)index[cities_[i]]=i;
        for(const auto& order:data.customers)order_city_.push_back(index.at(order.end));
        distance_.assign(n,std::vector<double>(n));from_depot_.resize(n);
        for(int i=0;i<n;++i) {
            from_depot_[i]=distance_of(data,data.customers.front().start,cities_[i]);
            if(!std::isfinite(from_depot_[i]))throw std::runtime_error("missing depot distance");
            for(int j=0;j<n;++j) {
                distance_[i][j]=distance_of(data,cities_[i],cities_[j]);
                if(!std::isfinite(distance_[i][j]))throw std::runtime_error("missing directed distance");
            }
        }
        choose_.resize(n+1);
        for(int i=0;i<=n;++i) {
            choose_[i][0]=1;
            for(int k=1;k<=4;++k)if(k<=i)
                choose_[i][k]=choose_[i-1][k-1]+choose_[i-1][k];
        }
        size_t total=0;
        for(int k=1;k<=4;++k){offset_[k]=total;total+=choose_[n][k];}
        if(total>50000000)throw std::runtime_error("table memory guard");
        entries_.resize(total);
        std::array<int,4> ids{};size_t built=0;
        for(int k=1;k<=std::min(4,n);++k) {
            std::function<void(int,int)> enumerate=[&](int depth,int first) {
                if(depth<k) {
                    for(int i=first;i<=n-(k-depth);++i){ids[depth]=i;enumerate(depth+1,i+1);}
                    return;
                }
                Entry& entry=entries_[rank(ids,k)];auto permutation=ids;
                do {
                    double d=from_depot_[permutation[0]];
                    for(int j=1;j<k;++j)d+=distance_[permutation[j-1]][permutation[j]];
                    if(d<entry.distance){entry.distance=d;for(int j=0;j<k;++j)entry.sequence[j]=uint16_t(permutation[j]);}
                } while(std::next_permutation(permutation.begin(),permutation.begin()+k));
                if((++built&4095)==0&&checkpoint)checkpoint();
            };
            enumerate(0,0);
        }
        if(checkpoint)checkpoint();
    }
    const Data* dataset()const{return data_;}
    size_t size()const{return entries_.size();}
    size_t city_count()const{return cities_.size();}
    size_t bytes()const{return entries_.size()*sizeof(Entry);}
    double distance(const std::vector<int>& orders)const {
        auto [ids,n]=destinations(orders);return entries_[rank(ids,n)].distance;
    }
    std::vector<int> visit_order(const std::vector<int>& orders)const {
        auto [ids,n]=destinations(orders);const auto& entry=entries_[rank(ids,n)];
        auto stable=orders;std::sort(stable.begin(),stable.end());
        std::vector<int> out;out.reserve(orders.size());
        for(int j=0;j<n;++j)for(int i:stable)if(order_city_[i]==entry.sequence[j])out.push_back(i);
        return out;
    }
    std::vector<int> nearest_neighbor_orders()const {
        std::vector<bool> used(cities_.size());std::vector<int> out;int current=-1;
        for(size_t step=0;step<cities_.size();++step) {
            int best=-1;double value=std::numeric_limits<double>::infinity();
            for(int j=0;j<int(cities_.size());++j)if(!used[j]) {
                const double d=current<0?from_depot_[j]:distance_[current][j];
                if(d<value){value=d;best=j;}
            }
            if(best<0)throw std::runtime_error("nearest-neighbor initialization failed");
            used[best]=true;current=best;
            for(int i=0;i<int(order_city_.size());++i)if(order_city_[i]==best)out.push_back(i);
        }
        return out;
    }
};
inline const OpenPathTable* active_route_table=nullptr;
}
