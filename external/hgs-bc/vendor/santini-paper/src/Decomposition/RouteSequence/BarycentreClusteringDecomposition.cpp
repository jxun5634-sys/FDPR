#include "BarycentreClusteringDecomposition.h"
#include "../ClusteringUtils/KMeans.h"
#include "../ClusteringUtils/KMedoids.h"

namespace genvrp {

    RouteSequenceDecomposition::SPList BarycentreClusteringDecomposition::getSubproblems(const Individual& mpIndividual, const SolverStatus& status) const {
        if(params.industrialRoute) {
            // Paper section 3.1.6: non-Euclidean BC uses route-to-route average
            // original client distances and k-medoids, not MDS barycentre distances.
            std::vector<int> active;
            for(size_t r=0;r<mpIndividual.routes.size();++r) if(!mpIndividual.routes[r].empty()) active.push_back(int(r));
            size_t k=std::min(active.size(),size_t(std::ceil(double(params.data.nbClients)/params.deco.targetMaxSpCustomers)));
            clustering::DistanceMatrix distances(active.size(),std::vector<double>(active.size()));
            for(size_t i=0;i<active.size();++i) for(size_t j=i+1;j<active.size();++j) {
                auto const& a=mpIndividual.routes[active[i]];auto const& b=mpIndividual.routes[active[j]];
                double sum=0;for(int u:a)for(int v:b)sum+=params.data.timeCost[u][v];
                distances[i][j]=distances[j][i]=sum/double(a.size()*b.size());
            }
            auto clusters=kmedoids::kMedoids(k,distances,{});SPList result;
            for(auto const& cluster:clusters) if(!cluster.empty()) {
                std::vector<int> indices;for(int r:cluster)indices.push_back(active[r]);
                result.push_back(std::make_unique<SubProblem>(params,mpIndividual,status,indices));
            }
            return result;
        }
        using namespace kmeans;

#ifndef BATCH_MODE
        std::cout << status.outPrefix << "[Decomposition] Starting barycentre clustering decomposition.\n";
#endif

        // Number of clusters to create (i.e., number of subproblems to create).
        const auto k = (std::size_t)std::ceil((double)params.data.nbClients / (double)params.deco.targetMaxSpCustomers);

        // Determine which routes are empty, as they should not be considered during clustering
        // (what's their barycentre?).
        auto emptyRoutes = std::vector<int>{};
        for(auto i = 0u; i < mpIndividual.routes.size(); ++i) {
            if(mpIndividual.routes[i].empty()) {
                emptyRoutes.push_back(i);
            }
        }

        // Get the clustering of the routes' barycentres via k-means.
        const auto clustering = kMeans(k, mpIndividual.barycentres, emptyRoutes);
        assert(clustering.size() == k);

        // We will now proceed to create k subproblems, one for each cluster.
        auto sps = std::vector<std::unique_ptr<SubProblem>>{};
        sps.reserve(k);

        // Cycle through each cluster. A cluster is a collection of indices
        // which index routes in base_individual.
        for(const auto& cluster : clustering) {
            if(!cluster.empty()) {
                // Create a subproblem with the routes indexed by the cluster.
                sps.push_back(std::make_unique<SubProblem>(params, mpIndividual, status, cluster));
            }
        }

        return sps;
    }
} // namespace genvrp
