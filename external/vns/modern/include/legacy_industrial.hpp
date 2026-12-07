#include "combo_items.hpp"
#pragma once
// Frozen existing Skyline and industrial loader; see provenance.json.
// Wu et al. (2022) Hybrid PSI, adapted to the project's open 2L-HFVRP.
// Adaptations: unlimited fleet, open routes, order splitting when a single
// order exceeds the largest truck, 90-degree rotation, <= 4 orders/route,
// and a 500 charge for every additional order on a route.
// No PocEval or exact packing oracle is used in this implementation.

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
struct SkyLine {
  double y, x1, x2;
};
struct SkyPoint {
  int line;
  bool right;
  double x, y;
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
  // Same four vehicle types used by the other C++ SOTA implementations.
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

static void merge_sky_lines(vector<SkyLine>& lines) {
  vector<SkyLine> merged;
  for (const SkyLine& line : lines) {
    if (line.x2 - line.x1 <= EPS) continue;
    if (!merged.empty() && abs(merged.back().y - line.y) <= EPS && abs(merged.back().x2 - line.x1) <= EPS)
      merged.back().x2 = line.x2;
    else
      merged.push_back(line);
  }
  lines.swap(merged);
}

// This follows the provided packing implementation: left/right skyline endpoints
// are candidates and the lowest resulting skyline height is selected.
static vector<SkyPoint> candidate_points(const vector<SkyLine>& lines) {
  vector<SkyPoint> points;
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    points.push_back({i, false, lines[i].x1, lines[i].y});
    points.push_back({i, true, lines[i].x2, lines[i].y});
  }
  return points;
}

static double placement_height(const vector<SkyLine>& lines, double x, double item_width, double vehicle_width) {
  if (x < -EPS || x + item_width > vehicle_width + EPS) return INF;
  double y = 0.0;
  for (const SkyLine& line : lines) {
    if (line.x2 <= x + EPS || line.x1 >= x + item_width - EPS) continue;
    y = max(y, line.y);
  }
  return y;
}

static void update_skyline(vector<SkyLine>& lines, double x, double y, double item_width, double item_length) {
  vector<SkyLine> updated;
  const double right = x + item_width;
  for (const SkyLine& line : lines) {
    if (line.x2 <= x + EPS || line.x1 >= right - EPS) {
      updated.push_back(line);
      continue;
    }
    if (line.x1 < x - EPS) updated.push_back({line.y, line.x1, x});
    if (line.x2 > right + EPS) updated.push_back({line.y, right, line.x2});
  }
  updated.push_back({y + item_length, x, right});
  sort(updated.begin(), updated.end(), [](const SkyLine& a, const SkyLine& b) { return a.x1 < b.x1; });
  lines.swap(updated);
  merge_sky_lines(lines);
}

static bool skyline_pack(vector<Item> items, double vehicle_length, double vehicle_width) {
  vector<SkyLine> lines{{0.0, 0.0, vehicle_width}};
  for (const Item& item : items) {
    bool found = false;
    SkyPoint selected{};
    double selected_width = 0.0, selected_length = 0.0;
    for (const SkyPoint& point : candidate_points(lines)) {
      for (int rotation = 0; rotation < 2; ++rotation) {
        const double item_width = rotation ? item.l : item.w;
        const double item_length = rotation ? item.w : item.l;
        const double x = point.right ? point.x - item_width : point.x;
        const double y = placement_height(lines, x, item_width, vehicle_width);
        if (!isfinite(y) || y + item_length > vehicle_length + EPS) continue;
        if (!found || y + EPS < selected.y || (abs(y - selected.y) <= EPS && !point.right && selected.right)) {
          selected = point;
          selected.y = y;
          selected_width = item_width;
          selected_length = item_length;
          found = true;
        }
      }
    }
    if (!found) return false;
    const double selected_x = selected.right ? selected.x - selected_width : selected.x;
    update_skyline(lines, selected_x, selected.y, selected_width, selected_length);
  }
  return true;
}

// Historical fragment-order Skyline used by the MS-HRPR final vehicle
// adjustment.  Unlike skyline_pack, it only exposes local-valley endpoints,
// tries the unrotated pallet first, and rotates only when that orientation has
// no feasible placement.  It also closes unusable gaps narrower than 0.2 m.
static vector<SkyPoint> legacy_candidate_points(const vector<SkyLine>& lines) {
  vector<SkyPoint> points;
  if (lines.empty()) return points;
  if (lines.size() == 1) {
    points.push_back({0, false, lines[0].x1, lines[0].y});
    points.push_back({0, true, lines[0].x2, lines[0].y});
    return points;
  }
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    if (i == 0) {
      points.push_back({i, false, lines[i].x1, lines[i].y});
      if (lines[i].y < lines[i + 1].y)
        points.push_back({i, true, lines[i].x2, lines[i].y});
    } else if (i + 1 == static_cast<int>(lines.size())) {
      if (lines[i].y < lines[i - 1].y)
        points.push_back({i, false, lines[i].x1, lines[i].y});
      points.push_back({i, true, lines[i].x2, lines[i].y});
    } else {
      if (lines[i].y < lines[i - 1].y)
        points.push_back({i, false, lines[i].x1, lines[i].y});
      if (lines[i].y < lines[i + 1].y)
        points.push_back({i, true, lines[i].x2, lines[i].y});
    }
  }
  return points;
}

static bool legacy_find_position(
    const vector<SkyLine>& lines, double item_width, double item_length,
    double vehicle_length, double vehicle_width,
    double& selected_x, double& selected_y) {
  constexpr double LEGACY_EPS = 1e-6;
  bool found = false;
  for (const SkyPoint& point : legacy_candidate_points(lines)) {
    const double x = point.right ? point.x - item_width : point.x;
    const double y = placement_height(lines, x, item_width, vehicle_width);
    if (!isfinite(y) || abs(y - point.y) > LEGACY_EPS ||
        point.y + item_length > vehicle_length + LEGACY_EPS)
      continue;
    if (!found || point.y + LEGACY_EPS < selected_y) {
      found = true;
      selected_x = x;
      selected_y = point.y;
    }
  }
  return found;
}

static void legacy_close_narrow_gaps(vector<SkyLine>& lines) {
  constexpr double LEGACY_EPS = 1e-6;
  constexpr double MIN_USEFUL_WIDTH = 0.2;
  if (lines.size() <= 1) return;
  for (int i = 0; i < static_cast<int>(lines.size()); ++i) {
    if (lines[i].x2 - lines[i].x1 + LEGACY_EPS >= MIN_USEFUL_WIDTH) continue;
    if (i == 0) {
      if (lines[i].y + LEGACY_EPS < lines[i + 1].y)
        lines[i].y = lines[i + 1].y;
    } else if (i + 1 == static_cast<int>(lines.size())) {
      if (lines[i].y + LEGACY_EPS < lines[i - 1].y)
        lines[i].y = lines[i - 1].y;
    } else if (lines[i].y + LEGACY_EPS < lines[i - 1].y &&
               lines[i].y + LEGACY_EPS < lines[i + 1].y) {
      lines[i].y = min(lines[i - 1].y, lines[i + 1].y);
    }
  }
  merge_sky_lines(lines);
}

static bool legacy_fragment_order_pack(
    const vector<Item>& items, double vehicle_length, double vehicle_width) {
  vector<SkyLine> lines{{0.0, 0.0, vehicle_width}};
  for (const Item& item : items) {
    double selected_x = 0.0, selected_y = 0.0;
    double item_width = item.w, item_length = item.l;
    if (!legacy_find_position(
            lines, item_width, item_length, vehicle_length, vehicle_width,
            selected_x, selected_y)) {
      item_width = item.l;
      item_length = item.w;
      if (!legacy_find_position(
              lines, item_width, item_length, vehicle_length, vehicle_width,
              selected_x, selected_y))
        return false;
    }
    update_skyline(lines, selected_x, selected_y, item_width, item_length);
    legacy_close_narrow_gaps(lines);
  }
  return true;
}

static bool packing_feasible(vector<Item> items, const Vehicle& vehicle) {

 eq::checkpoint();unified_combo::Layout layout;
 return unified_combo::pack(items,vehicle.length,vehicle.width,layout);
}

