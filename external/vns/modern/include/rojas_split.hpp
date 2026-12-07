#pragma once
#include "route_core.hpp"

namespace modern {
// Rojas section 1/4: retain unchanged auxiliary-graph arcs between neighbouring
// permutations. A row belongs to its first customer, not its current index:
// relocating an unchanged sequence therefore reuses its outgoing typed arcs.
// Only rows whose next <=4 customers changed are rebuilt. Costs remain cached
// by the shared ordered-route evaluator. Recompute shortest-path labels in the
// SAME SPFA and tie order as split(); no incremental-label assumption is made.
class RojasIncrementalSplit {
    struct Row {
        std::vector<int> window;
        std::vector<Column> arcs;
    };
    RouteEvaluator& eval_;
    std::unordered_map<int, Row> rows_;
public:
    long long rebuilt_rows = 0, reused_rows = 0;
    explicit RojasIncrementalSplit(RouteEvaluator& eval) : eval_(eval) {}
    SplitResult operator()(const std::vector<int>& permutation) {
        const int n=int(permutation.size());
        std::vector<const Row*> adjacency(n);
        SplitResult result;
        for(int i=0;i<n;++i) {
            std::vector<int> window(permutation.begin()+i,permutation.begin()+std::min(n,i+4));
            auto& row=rows_[permutation[i]];
            if(row.window==window) ++reused_rows;
            else {
                ++rebuilt_rows;
                row.window=std::move(window);row.arcs.clear();
                std::vector<int> route;
                for(int client:row.window) {
                    route.push_back(client);
                    for(int v=0;v<int(eval_.data().vehicles.size());++v) {
                        const double cost=eval_(route,v);
                        if(std::isfinite(cost)) row.arcs.push_back({eval_.visit_order(route),v,cost});
                    }
                }
            }
            adjacency[i]=&row;
            result.arcs.insert(result.arcs.end(),row.arcs.begin(),row.arcs.end());
        }
        std::vector<double> label(n+1,INF);label[0]=0;
        std::vector<int> from(n+1,-1);
        std::vector<Column> previous(n+1);
        std::queue<int> queue;queue.push(0);
        std::vector<bool> queued(n+1,false);queued[0]=true;
        while(!queue.empty()) {
            const int i=queue.front();queue.pop();queued[i]=false;
            if(i==n) continue;
            for(const auto& column:adjacency[i]->arcs) {
                const int j=i+int(column.orders.size());
                if(label[i]+column.cost<label[j]) {
                    label[j]=label[i]+column.cost;from[j]=i;previous[j]=column;
                    if(!queued[j]) {queue.push(j);queued[j]=true;}
                }
            }
        }
        result.solution.cost=label[n];
        if(!std::isfinite(label[n])) return result;
        for(int j=n;j>0;j=from[j]) {
            if(from[j]<0) throw std::runtime_error("broken Rojas Split predecessor");
            result.solution.routes.push_back(previous[j]);
        }
        std::reverse(result.solution.routes.begin(),result.solution.routes.end());
        return result;
    }
};
} // namespace modern
