#pragma once
#include "route_core.hpp"
#include "cbc_model.hpp"

namespace modern {
// Section 3.2 interpretation explicitly selected by the user. Position-based
// binary path formulation; assignments and SP vehicle are fixed. No return arc.
// There is no time window in the target problem. Loading recognition remains
// the user's existing Skyline: unrecognised orders of visits receive a no-good.
inline Column refine_route_ilp(const Column& route, RouteEvaluator& eval,
                               long long& solves, long long& evaluations) {
    const auto& data = eval.data();
    const int n = int(route.orders.size());
    if (n < 1 || n > 4 || !std::isfinite(eval(route.orders, route.vehicle)))
        throw std::runtime_error("invalid route entering refiner");
    const double rate = data.vehicles.at(route.vehicle).distance_cost;
    std::vector<std::vector<int>> excluded;
    for (;;) {
        // CBC's C API advises against modifying and resolving a solved model.
        // Rebuild with all recognition cuts, preserving the complete ILP.
        CbcModel model;
        std::vector<std::vector<int>> z(n, std::vector<int>(n));
        for (int i = 0; i < n; ++i) for (int p = 0; p < n; ++p) {
            const auto& customer = data.customers.at(route.orders[i]);
            z[i][p] = model.binary(p == 0 ? rate * distance_of(data, customer.start, customer.end) : 0);
        }
        for (int i = 0; i < n; ++i) model.row(z[i], std::vector<double>(n, 1), 'E', 1);
        for (int p = 0; p < n; ++p) {
            std::vector<int> indices;
            for (int i = 0; i < n; ++i) indices.push_back(z[i][p]);
            model.row(indices, std::vector<double>(n, 1), 'E', 1);
        }
        for (int p = 0; p + 1 < n; ++p) {
            std::vector<std::vector<int>> edges(n, std::vector<int>(n, -1));
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) if (i != j)
                edges[i][j] = model.binary(rate * distance_of(data,
                    data.customers.at(route.orders[i]).end, data.customers.at(route.orders[j]).end));
            for (int i = 0; i < n; ++i) {
                std::vector<int> out{z[i][p]}, in{z[i][p + 1]};
                std::vector<double> coefficients(n, 1); coefficients[0] = -1;
                for (int j = 0; j < n; ++j) if (j != i) {
                    out.push_back(edges[i][j]); in.push_back(edges[j][i]);
                }
                model.row(out, coefficients, 'E', 0);
                model.row(in, coefficients, 'E', 0);
            }
        }
        for (const auto& permutation : excluded) {
            std::vector<int> indices;
            for (int p = 0; p < n; ++p) indices.push_back(z[permutation[p]][p]);
            model.row(indices, std::vector<double>(n, 1), 'L', n - 1);
        }
        auto solution = model.solve(); ++solves;
        std::vector<int> permutation(n, -1), orders(n, -1);
        for (int p = 0; p < n; ++p) for (int i = 0; i < n; ++i) if (solution[z[i][p]] > .5) {
            if (permutation[p] != -1) throw std::runtime_error("refiner position assigned twice");
            permutation[p] = i; orders[p] = route.orders[i];
        }
        if (std::find(orders.begin(), orders.end(), -1) != orders.end()) throw std::runtime_error("refiner omitted order");
        double cost = eval(orders, route.vehicle); ++evaluations;
        if (std::isfinite(cost)) {
            double objective = model.objective() + 500.0 * (n - 1);
            if (std::abs(objective - cost) > 1e-6 * std::max(1.0, std::abs(cost)))
                throw std::runtime_error("refiner objective differs from route evaluation");
            if (cost > route.cost + 1e-6 * std::max(1.0, std::abs(route.cost)))
                throw std::runtime_error("optimal refiner worsened its feasible input");
            return {orders, route.vehicle, cost};
        }
        excluded.push_back(std::move(permutation));
    }
}
} // namespace modern
