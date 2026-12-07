#pragma once
#include "route_core.hpp"

namespace modern {
struct HgsRouteValue {
    double base_cost = INF, excess_weight = 0;
    bool hard_feasible = false;
    double penalised(double weight_penalty) const {
        if (!std::isfinite(weight_penalty) || weight_penalty < 0)
            throw std::runtime_error("invalid HGS weight penalty");
        return hard_feasible ? base_cost + weight_penalty * excess_weight : INF;
    }
};

// User-confirmed domain: weight may be penalised temporarily; four orders and
// the existing Skyline recognizer remain hard. Cached values do not depend on
// the adaptive penalty, so changing the penalty cannot leave stale costs.
class HgsRouteEvaluator {
    const Data& data_;
    std::unordered_map<std::string, HgsRouteValue> cache_;
public:
    explicit HgsRouteEvaluator(const Data& data) : data_(data) {}
    const Data& data() const { return data_; }
    HgsRouteValue operator()(const std::vector<int>& orders, int vehicle) {
        if (vehicle < 0 || vehicle >= int(data_.vehicles.size())) return {};
        if (orders.empty()) return {0, 0, true};
        if (orders.size() > 4) return {};
        auto id = key(orders, vehicle);
        if (auto found = cache_.find(id); found != cache_.end()) return found->second;
        std::set<int> seen;
        std::vector<Item> items;
        double weight = 0, area = 0;
        for (int i : orders) {
            if (i < 0 || i >= int(data_.customers.size()) || !seen.insert(i).second) return {};
            const auto& order = data_.customers[i];
            weight += order.weight;
            for (const auto& item : order.items) { items.push_back(item); area += item.l*item.w; }
        }
        const auto& v = data_.vehicles[vehicle];
        if (!mshprp_packing::bridge.evaluate(data_, orders, vehicle)) return cache_[id] = {};
        return cache_[id] = {v.distance_cost*open_distance(data_, orders)+500.0*(orders.size()-1),
                             std::max(0.0, weight-v.capacity), true};
    }
    Column best(const std::vector<int>& orders, double weight_penalty) {
        Column selected{orders};
        for (int v=0; v<int(data_.vehicles.size()); ++v) {
            double cost = (*this)(orders, v).penalised(weight_penalty);
            if (cost < selected.cost) selected = {orders, v, cost};
        }
        return selected;
    }
};

struct MdsCoordinates {
    std::map<std::string, std::array<double,2>> cities;
    double stress = INF, mean_relative_error = 0, max_relative_error = 0;
};
inline double mds_stress(const std::vector<std::array<double,2>>& x,
                         const std::vector<std::vector<double>>& delta) {
    double value = 0;
    for (int i=0; i<int(x.size()); ++i) for (int j=i+1; j<int(x.size()); ++j) {
        double dx=x[i][0]-x[j][0], dy=x[i][1]-x[j][1];
        double error=std::sqrt(dx*dx+dy*dy)-delta[i][j]; value += error*error;
    }
    return value;
}

// Direct adaptation of the existing ms_br_2016.cpp:79-107 metric SMACOF.
// Sorted ALL distance-matrix city names, four starts, seed42, 300 iterations,
// relative stress tolerance1e-9. No independent-axis rescaling or cost changes.
inline MdsCoordinates industrial_mds(const Data& data) {
    std::set<std::string> name_set;
    for (const auto& entry : data.distances) { name_set.insert(entry.first.first); name_set.insert(entry.first.second); }
    std::vector<std::string> names(name_set.begin(), name_set.end());
    const int n=int(names.size());
    if (n<2) throw std::runtime_error("existing MDS convention requires at least two matrix cities");
    std::vector<std::vector<double>> delta(n,std::vector<double>(n));
    double mean=0; int pairs=0;
    for(int i=0;i<n;++i) for(int j=i+1;j<n;++j) {
        double d=distance_of(data,names[i],names[j]);
        if(!std::isfinite(d)||d<=0) throw std::runtime_error("existing MDS convention requires positive complete intercity distances");
        delta[i][j]=delta[j][i]=d; mean+=d; ++pairs;
    }
    mean/=pairs;
    std::vector<std::array<double,2>> best;
    MdsCoordinates result;
    std::mt19937 rng(42); std::normal_distribution<double> normal(0,mean*.25);
    for(int start=0;start<4;++start) {
        std::vector<std::array<double,2>> x(n);
        for(auto& q:x) q={normal(rng),normal(rng)};
        for(int it=0;it<300;++it) {
            std::vector<std::vector<double>> b(n,std::vector<double>(n));
            for(int i=0;i<n;++i) for(int j=i+1;j<n;++j) {
                double dx=x[i][0]-x[j][0],dy=x[i][1]-x[j][1],d=std::sqrt(dx*dx+dy*dy);
                double value=d>EPS?-delta[i][j]/d:0;
                b[i][j]=b[j][i]=value; b[i][i]-=value; b[j][j]-=value;
            }
            std::vector<std::array<double,2>> next(n,{0,0});
            for(int i=0;i<n;++i) for(int j=0;j<n;++j) {
                next[i][0]+=b[i][j]*x[j][0]/n; next[i][1]+=b[i][j]*x[j][1]/n;
            }
            double old=mds_stress(x,delta),now=mds_stress(next,delta);
            x.swap(next);
            if(old-now<=1e-9*std::max(1.0,old)) break;
        }
        double stress=mds_stress(x,delta);
        if(stress<result.stress) { result.stress=stress; best=x; }
    }
    double cx=0,cy=0;
    for(const auto& q:best) { cx+=q[0];cy+=q[1]; } cx/=n;cy/=n;
    for(int i=0;i<n;++i) { best[i][0]-=cx;best[i][1]-=cy;result.cities[names[i]]=best[i]; }
    for(int i=0;i<n;++i) for(int j=i+1;j<n;++j) {
        double dx=best[i][0]-best[j][0],dy=best[i][1]-best[j][1];
        double rel=std::abs(std::sqrt(dx*dx+dy*dy)-delta[i][j])/delta[i][j];
        result.mean_relative_error+=rel; result.max_relative_error=std::max(result.max_relative_error,rel);
    }
    result.mean_relative_error/=pairs;
    return result;
}
} // namespace modern
