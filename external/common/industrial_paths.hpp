#pragma once
#include "../../fdpr/native/integration/open_paths.hpp"
#include <cstdlib>
#include <fstream>
#include <memory>
#include <vector>

// One single-core process per trial. The launcher builds both arrays inside
// the time limit using exactly the same FDPR build function and input parser.
namespace industrial_paths {
class RunTable {
    std::vector<int> cities_;
    std::vector<double> distances_, matrix_;
    std::vector<std::uint8_t> codes_;
    std::unique_ptr<fdpr_paths::Table> table_;
public:
    void load(std::size_t orders) {
        const char* path = std::getenv("FDPR_OPEN_PATH_TABLE");
        if (!path) throw std::runtime_error("missing FDPR open-path table");
        std::ifstream input(std::string(path) + ".index", std::ios::binary);
        int n = 0;
        input.read(reinterpret_cast<char*>(&n), sizeof(n));
        fdpr_paths::Index index(n);
        cities_.resize(orders);
        input.read(reinterpret_cast<char*>(cities_.data()), orders * sizeof(int));
        matrix_.resize((n+1) * (n+1));
        input.read(reinterpret_cast<char*>(matrix_.data()), matrix_.size() * sizeof(double));
        if (!input || input.peek() != EOF) throw std::runtime_error("invalid table input index");
        for (int city : cities_) if (city < 0 || city >= n)
            throw std::runtime_error("invalid table city ID");
        std::ifstream file(path, std::ios::binary);
        distances_.resize(index.size);
        codes_.resize(index.size);
        file.read(reinterpret_cast<char*>(distances_.data()), index.size * sizeof(double));
        file.read(reinterpret_cast<char*>(codes_.data()), index.size);
        if (!file || file.peek() != EOF) throw std::runtime_error("invalid table length");
        fdpr_paths::View view{static_cast<std::size_t>(n), orders, index.size,
                              cities_.data(), distances_.data(), codes_.data(), matrix_.data()};
        table_ = std::make_unique<fdpr_paths::Table>(view);
    }

    double distance(const std::vector<int>& orders) const {
        if (!table_ || orders.empty() || orders.size() > 4)
            throw std::invalid_argument("invalid FDPR route");
        int ids[4];
        for (std::size_t i = 0; i < orders.size(); ++i) ids[i] = cities_.at(orders[i]);
        return table_->distance(ids, orders.size());
    }

    std::vector<int> visits(std::vector<int> orders) const {
        if (!table_ || orders.empty() || orders.size() > 4)
            throw std::invalid_argument("invalid FDPR route");
        std::sort(orders.begin(), orders.end());
        int ids[4], k = 0;
        for (int i : orders) ids[k++] = cities_.at(i);
        const auto stops = table_->stops(ids, k);
        std::vector<int> result;
        for (int city : stops)
            for (int i : orders) if (cities_[i] == city) result.push_back(i);
        return result;
    }
};
inline RunTable paths;
}  // namespace industrial_paths
