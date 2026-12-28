// g++ -std=c++20 -O2 external/ils-br/test_permutation.cpp -ldl -o /tmp/test_ils_order
#define ILS_BR_TEST
#include "../common/combo_items.hpp"
#include "../common/eq_runtime.hpp"
#include "ils_br.cpp"

int main() {
    D d;
    d.v = {{8000, 7.2, 2.3, 5.5}, {14000, 9.1, 2.3, 6.5}};
    for (string city : {"A", "B", "A", "C", "D"})
        d.c.push_back({to_string(d.c.size()), "O", city, 10, {}});
    // A-B-A-C (5 km) undercuts every legal tour. Repeated stops must be
    // excluded before taking the minimum, even on a nonmetric road matrix.
    const int km[5][5] = {{0,1,100,100,90}, {1,0,1,2,70}, {100,1,0,100,20},
                          {100,2,100,0,3}, {90,70,20,3,0}};
    const string city = "OABCD";
    for (int i = 0; i < 5; ++i)
        for (int j = 0; j < 5; ++j)
            d.m[{city.substr(i,1),city.substr(j,1)}] = km[i][j];
    Search search(d, 1);
    auto check = [&](vector<int> orders, int vehicle, double expected) {
        Solution s{{orders, vehicle}};
        search.apply_cache(s);
        const auto& r = s.at(0);
        auto sorted = r.x;
        sort(sorted.begin(), sorted.end());
        sort(orders.begin(), orders.end());
        if (s.size() != 1 || r.v != vehicle || sorted != orders ||
            abs(search.cost(s) - expected) > 1e-8)
            throw runtime_error("wrong route membership, vehicle or cost: got " +
                                to_string(search.cost(s)) + ", expected " + to_string(expected));
    };
    check({0,1,2}, 0, 1011);          // A-A-B costs 2 km plus two extra orders
    check({1,2,0}, 1, 1013);          // same membership, new vehicle rate
    check({0,1,2,3}, 0, 2061);        // A-A-B-C costs 102 km
    check({3,0,4,1}, 0, 1637.5);      // A-B-D-C costs 25 km, no return to O
    check({4}, 0, 495);
}
