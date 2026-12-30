#pragma once
#include <combo_items.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace std;
constexpr double EPS = 1e-8;
constexpr double INF = numeric_limits<double>::infinity();

struct Item {
  double l, w, weight;
};
struct Customer {
  string id, start, end;
  vector<Item> items;
  double weight = 0;
};
struct Vehicle {
  int type;
  double capacity, length, width, distance_cost;
};
struct Route {
  vector<int> customers;
  int vehicle = -1;
  double cost = INF;
};
struct Decoded {
  double cost = INF;
  vector<Route> routes;
};
struct Data {
  vector<Customer> customers;
  vector<Vehicle> vehicles;
  map<pair<string, string>, double> distances;
};

static vector<string> split_csv(const string& line) {
  vector<string> fields;
  string field;
  stringstream input(line);
  while (getline(input, field, ',')) fields.push_back(field);
  return fields;
}

static double distance_of(const Data& data, const string& from, const string& to) {
  if (from == to) return 0.0;
  const auto it = data.distances.find({from, to});
  return it == data.distances.end() ? INF : it->second;
}

static bool load(const char* order_path, const char* distance_path, Data& data) {
  data.vehicles = {
      {4, 8000, 7.2, 2.3, 5.5}, {3, 14000, 9.1, 2.3, 6.5}, {2, 24000, 12.1, 2.5, 9.0}, {1, 27000, 16.1, 2.5, 10.0}};
  ifstream orders(order_path);
  string line;
  if (!orders) return false;
  getline(orders, line);
  const Vehicle& largest = data.vehicles.back();
  const char* fixed_flag = std::getenv("FDPR_FIXED_SUBORDERS");
  const bool fixed_suborders = fixed_flag != nullptr && string(fixed_flag) == "1";
  while (getline(orders, line)) {
    const auto f = split_csv(line);
    if (f.size() < 11) continue;
    const int quantity = atoi(f[5].c_str());
    const double total_weight = atof(f[6].c_str());
    const double length = atof(f[8].c_str());
    const double width = atof(f[9].c_str());
    if (quantity <= 0 || total_weight <= 0 || length <= 0 || width <= 0) continue;
    const double unit_weight = total_weight / quantity;
    const int by_weight = static_cast<int>(floor(largest.capacity / unit_weight));
    const int by_area = static_cast<int>(floor(largest.length * largest.width / (length * width)));
    const int by_grid = max(static_cast<int>(floor(largest.length / length) * floor(largest.width / width)),
                            static_cast<int>(floor(largest.length / width) * floor(largest.width / length)));
    // Published industrial inputs already contain fixed sub-orders.  Keep
    // each row intact; the original split rule applies only to raw orders.
    const int split_capacity = fixed_suborders ? quantity : min({by_weight, by_area, by_grid});
    if (split_capacity < 1) {
      cerr << "unloadable order " << f[0] << '\n';
      return false;
    }
    for (int first = 0; first < quantity; first += split_capacity) {
      const int count = min(split_capacity, quantity - first);
      Customer customer;
      customer.id = f[0] + (quantity > split_capacity ? "_sub_" + to_string(first / split_capacity + 1) : "");
      customer.start = f[2];
      customer.end = f[3];
      customer.weight = count * unit_weight;
      customer.items.assign(count, {length, width, unit_weight});
      data.customers.push_back(move(customer));
    }
  }
  ifstream distances(distance_path);
  if (!distances) return false;
  getline(distances, line);
  while (getline(distances, line)) {
    const auto f = split_csv(line);
    if (f.size() < 3) continue;
    const double d = atof(f[2].c_str());
    data.distances[{f[0], f[1]}] = d;
    data.distances[{f[1], f[0]}] = d;
  }
  vector<string> cities;
  for (const Customer& customer : data.customers) {
    if (find(cities.begin(), cities.end(), customer.start) == cities.end()) cities.push_back(customer.start);
    if (find(cities.begin(), cities.end(), customer.end) == cities.end()) cities.push_back(customer.end);
  }
  for (int i = 0; i < static_cast<int>(cities.size()); ++i)
    for (int j = i + 1; j < static_cast<int>(cities.size()); ++j)
      if (!data.distances.count({cities[i], cities[j]})) {
        cerr << "missing distance: " << cities[i] << " -> " << cities[j] << '\n';
        return false;
      }
  return !data.customers.empty();
}
