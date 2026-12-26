#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

// The Python owner keeps the read-only arrays alive for the entire context.
// Match NativePaths in fdpr/open_paths.py. The depot is matrix row city_count.
namespace fdpr_paths {
struct View {
    std::size_t city_count, order_count, entry_count;
    const int* order_cities;
    const double* distances;
    const std::uint8_t* permutations;
    const double* matrix;
};

class Index {
    std::vector<std::array<std::size_t, 5>> choose_;
    std::array<std::size_t, 5> offset_{};
public:
    std::size_t size = 0;

    explicit Index(std::size_t n) {
        if (!n || n > 256) throw std::invalid_argument("invalid destination count");
        choose_.resize(n + 1);
        for (std::size_t i = 0; i <= n; ++i) {
            choose_[i][0] = 1;
            for (std::size_t j = 1; j <= 4 && j <= i; ++j)
                choose_[i][j] = choose_[i-1][j-1] + choose_[i-1][j];
        }
        for (int k = 1; k <= 4; ++k) {
            offset_[k] = size;
            size += choose_[n][k];
        }
    }

    // Combinatorial number system. Each subset has one slot irrespective of
    // insertion order, multiplicities, vehicle choice or loading order.
    std::size_t rank(const int* sorted, int k) const {
        std::size_t result = offset_[k];
        for (int j = 0; j < k; ++j) result += choose_[sorted[j]][j+1];
        return result;
    }
};

class Table {
    View data_{};
    Index index_;
    std::unordered_map<std::string, int> cities_;

    int canonicalize(int* ids, int count) const {
        if (count < 1 || count > 4) throw std::invalid_argument("expected 1..4 fixed orders");
        int k = 0;
        for (int i = 0; i < count; ++i) {
            const int id = ids[i];
            if (static_cast<unsigned>(id) >= data_.city_count)
                throw std::out_of_range("unknown destination in open path");
            int j = 0;
            while (j < k && ids[j] < id) ++j;
            if (j < k && ids[j] == id) continue;
            for (int p = k; p > j; --p) ids[p] = ids[p-1];
            ids[j] = id;
            ++k;
        }
        return k;
    }

public:
    explicit Table(const View& view) : data_(view), index_(view.city_count) {
        if (view.entry_count != index_.size || !view.order_cities || !view.distances ||
            !view.permutations || !view.matrix)
            throw std::invalid_argument("invalid exact open-path table");
    }

    template<class Orders>
    void bind(const Orders& orders) {
        if (orders.size() != data_.order_count || orders.empty())
            throw std::invalid_argument("open-path order count mismatch");
        for (std::size_t i = 0; i < orders.size(); ++i) {
            const int id = data_.order_cities[i];
            if (static_cast<unsigned>(id) >= data_.city_count ||
                orders[i].start != orders.front().start ||
                cities_.emplace(orders[i].end, id).first->second != id)
                throw std::invalid_argument("open-path destination mismatch");
        }
        if (cities_.size() != data_.city_count)
            throw std::invalid_argument("open-path city count mismatch");
    }

    int city(const std::string& name) const { return cities_.at(name); }
    int order_city(std::size_t i) const { return data_.order_cities[i]; }
    int depot() const { return static_cast<int>(data_.city_count); }

    double distance(const int* input, int count) const {
        if (count < 1 || count > 4) throw std::invalid_argument("expected 1..4 fixed orders");
        int ids[4];
        std::copy_n(input, count, ids);
        const int k = canonicalize(ids, count);
        return data_.distances[index_.rank(ids, k)];
    }

    std::vector<int> stops(int* ids, int count) const {
        const int k = canonicalize(ids, count);
        const auto code = data_.permutations[index_.rank(ids, k)];
        std::vector<int> result;
        result.reserve(k);
        for (int j = 0; j < k; ++j) result.push_back(ids[(code >> (2 * j)) & 3]);
        return result;
    }

    template<class Orders>
    double distance_for(const Orders& orders) const {
        if (orders.empty()) return 0;
        if (orders.size() > 4) throw std::invalid_argument("more than four fixed orders");
        int ids[4], n = 0;
        for (const auto& order : orders) ids[n++] = city(order.end);
        return distance(ids, n);
    }

    // Keep the decoder's packing manifest intact. Only the travel legs use
    // the stored visit sequence. Additional orders at a stop still pay the fee.
    template<class Car>
    double finalize(Car& route) const {
        route.order_cost.clear();
        const auto n = route.orderseq.size();
        if (!n) return 0;
        if (n > 4) throw std::invalid_argument("more than four fixed orders");
        int ids[4];
        for (std::size_t i = 0; i < n; ++i) ids[i] = city(route.orderseq[i].end);
        const int k = canonicalize(ids, static_cast<int>(n));
        const auto slot = index_.rank(ids, k);
        const auto code = data_.permutations[slot];
        int prev = depot();
        const double rate = route.thiscartype.cost;
        for (int step = 0; step < k; ++step) {
            const int next = ids[(code >> (step * 2)) & 3];
            const double leg = data_.matrix[prev * (data_.city_count + 1) + next];
            route.order_cost.push_back(leg * rate + (step ? 500.0 : 0.0));
            prev = next;
        }
        route.order_cost.resize(n, 500.0);
        return data_.distances[slot] * rate + 500.0 * (n - 1);
    }
};

// Each decoder worker owns its context. Do not leave a pointer to a previous
// case installed between C ABI calls, including when an evaluation throws.
inline thread_local const Table* current = nullptr;
struct Scope {
    const Table* previous;
    explicit Scope(const Table& t) : previous(current) { current = &t; }
    ~Scope() { current = previous; }
};
inline const Table& active() {
    if (!current) throw std::logic_error("exact open-path table not bound");
    return *current;
}
}  // namespace fdpr_paths
