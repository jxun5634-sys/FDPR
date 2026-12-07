// Standalone route evaluation has no decoder bookkeeping context.
bool g_fast_context_bookkeeping = false;
#include "combo_car.h"
// Standalone C ABI for evaluating arbitrary route fragments with the exact
// skyline packing implementation used by the frozen dynamic decoder.
//
// This project links the frozen source snapshot read-only.  It does not alter
// the frozen PocEval DLL or any of its source files.

#ifdef _WIN32
#define POC_EXPORT __declspec(dllexport)
#else
#define POC_EXPORT __attribute__((visibility("default")))
#endif
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include "Problems.h"
#include <vector>

#include "OrderData.h"
#include "PackingStrategy.h"
#include "car.h"

namespace {

struct CostDistance {
    std::string start;
    std::string end;
    double distance;
};

struct RouteEvalContext {
    std::vector<CostDistance> distances;
    std::vector<orderdata> share_orders;
    std::vector<cartype> vehicle_types;
    std::string last_detail;
};

void WriteError(char* error, int capacity, const std::string& message) {
    if (error == nullptr || capacity <= 0) return;
    std::strncpy(error, message.c_str(), static_cast<size_t>(capacity - 1));
    error[capacity - 1] = '\0';
}

bool LoadContext(RouteEvalContext& context, const char* distance_path,
                 const char* order_path, std::string& error) {
    std::ifstream distance_file(distance_path);
    if (!distance_file) {
        error = "cannot open distance CSV";
        return false;
    }
    std::string line;
    std::getline(distance_file, line);
    while (std::getline(distance_file, line)) {
        std::stringstream row(line);
        std::string start;
        std::string end;
        std::string distance_text;
        std::getline(row, start, ',');
        std::getline(row, end, ',');
        std::getline(row, distance_text, ',');
        if (start.empty() || end.empty() || distance_text.empty()) continue;
        CostDistance distance;
        distance.start = start;
        distance.end = end;
        distance.distance =
            std::strtod(distance_text.c_str(), nullptr);
        context.distances.push_back(distance);
        std::swap(distance.start, distance.end);
        context.distances.push_back(distance);
    }

    context.vehicle_types.push_back({16.5f, 16.1f, 2.5f, 27000, 10});
    context.vehicle_types.push_back({12.5f, 12.1f, 2.5f, 24000, 9});
    context.vehicle_types.push_back({9.6f, 9.1f, 2.3f, 14000, 6.5f});
    context.vehicle_types.push_back({7.6f, 7.2f, 2.3f, 8000, 5.5f});

    std::ifstream order_file(order_path);
    if (!order_file) {
        error = "cannot open order CSV";
        return false;
    }
    std::getline(order_file, line);
    while (std::getline(order_file, line)) {
        std::stringstream row(line);
        std::vector<std::string> fields;
        std::string field;
        while (std::getline(row, field, ',')) fields.push_back(field);
        if (fields.size() < 11) continue;

        orderdata order;
        order.ordernum = fields[0];
        order.start = fields[2];
        order.end = fields[3];
        order.taonum = std::atoi(fields[4].c_str());
        order.tuonum = std::atoi(fields[5].c_str());
        order.weight = std::atoi(fields[6].c_str());
        order.weightpertuo =
            static_cast<float>(std::atof(fields[7].c_str()));
        order.lengthpertuo =
            static_cast<float>(std::atof(fields[8].c_str()));
        order.widthpertuo =
            static_cast<float>(std::atof(fields[9].c_str()));
        order.carshareflag = fields[10] == "1";
        order.Initial(context.vehicle_types.front());
        if (order.carshareflag) context.share_orders.push_back(order);
    }
    if (context.share_orders.empty()) {
        error = "the order CSV contains no shareable orders";
        return false;
    }
    return true;
}

double LookupDistance(const RouteEvalContext& context, const std::string& start,
                      const std::string& end) {
    if (start == end) return 0.0;
    for (const auto& distance : context.distances) {
        if (distance.start == start && distance.end == end) {
            return distance.distance;
        }
    }
    return std::numeric_limits<double>::infinity();
}

double NearestNeighborDistance(
    const RouteEvalContext& context,
    const std::vector<int>& order_indices) {
    if (order_indices.empty()) return 0.0;
    std::string current =
        context.share_orders[static_cast<size_t>(order_indices.front())].start;
    std::vector<bool> visited(order_indices.size(), false);
    double total = 0.0;
    for (size_t step = 0; step < order_indices.size(); ++step) {
        size_t best = order_indices.size();
        double best_distance = std::numeric_limits<double>::infinity();
        for (size_t candidate = 0; candidate < order_indices.size();
             ++candidate) {
            if (visited[candidate]) continue;
            const auto& order = context.share_orders[
                static_cast<size_t>(order_indices[candidate])];
            const double distance =
                LookupDistance(context, current, order.end);
            if (distance < best_distance) {
                best_distance = distance;
                best = candidate;
            }
        }
        if (best == order_indices.size() ||
            !std::isfinite(best_distance)) {
            return std::numeric_limits<double>::infinity();
        }
        visited[best] = true;
        total += best_distance;
        current = context.share_orders[
            static_cast<size_t>(order_indices[best])].end;
    }
    return total;
}

struct FullPallet {
    double length = 0.0;
    double width = 0.0;
    double area = 0.0;
    int source_position = 0;
};

struct FullSkyLine {
    double y = 0.0;
    double x1 = 0.0;
    double x2 = 0.0;
};

void MergeFullSkyLines(std::vector<FullSkyLine>& lines) {
    std::vector<FullSkyLine> merged;
    for (const auto& line : lines) {
        if (line.x2 - line.x1 <= 1e-9) continue;
        if (!merged.empty() &&
            std::abs(merged.back().y - line.y) <= 1e-9 &&
            std::abs(merged.back().x2 - line.x1) <= 1e-9) {
            merged.back().x2 = line.x2;
        } else {
            merged.push_back(line);
        }
    }
    lines.swap(merged);
}

double FullPlacementHeight(
    const std::vector<FullSkyLine>& lines, double x, double item_width,
    double vehicle_width) {
    if (x < -1e-9 || x + item_width > vehicle_width + 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    double y = 0.0;
    for (const auto& line : lines) {
        if (line.x2 <= x + 1e-9 ||
            line.x1 >= x + item_width - 1e-9) continue;
        y = std::max(y, line.y);
    }
    return y;
}

void UpdateFullSkyLines(
    std::vector<FullSkyLine>& lines, double x, double y,
    double item_width, double item_length) {
    const double right = x + item_width;
    std::vector<FullSkyLine> updated;
    for (const auto& line : lines) {
        if (line.x2 <= x + 1e-9 || line.x1 >= right - 1e-9) {
            updated.push_back(line);
            continue;
        }
        if (line.x1 < x - 1e-9) updated.push_back({line.y, line.x1, x});
        if (line.x2 > right + 1e-9) updated.push_back({line.y, right, line.x2});
    }
    updated.push_back({y + item_length, x, right});
    std::sort(updated.begin(), updated.end(),
        [](const FullSkyLine& a, const FullSkyLine& b) {
            return a.x1 < b.x1;
        });
    lines.swap(updated);
    MergeFullSkyLines(lines);
}

bool PackFullPallets(
    const std::vector<FullPallet>& pallets, double vehicle_length,
    double vehicle_width, bool globally_rotated) {
    std::vector<FullSkyLine> lines{{0.0, 0.0, vehicle_width}};
    for (const auto& pallet : pallets) {
        const double base_length = globally_rotated ? pallet.width : pallet.length;
        const double base_width = globally_rotated ? pallet.length : pallet.width;
        bool found = false;
        double selected_y = std::numeric_limits<double>::infinity();
        double selected_x = 0.0;
        double selected_width = 0.0;
        double selected_length = 0.0;
        bool selected_from_right = true;
        for (const auto& line : lines) {
            for (int side = 0; side < 2; ++side) {
                for (int rotation = 0; rotation < 2; ++rotation) {
                    const bool from_right = side != 0;
                    const double item_width = rotation ? base_length : base_width;
                    const double item_length = rotation ? base_width : base_length;
                    const double anchor = from_right ? line.x2 : line.x1;
                    const double x = from_right ? anchor - item_width : anchor;
                    const double y = FullPlacementHeight(
                        lines, x, item_width, vehicle_width);
                    if (!std::isfinite(y) ||
                        y + item_length > vehicle_length + 1e-9) continue;
                    if (!found || y < selected_y - 1e-9 ||
                        (std::abs(y - selected_y) <= 1e-9 &&
                         !from_right && selected_from_right)) {
                        found = true;
                        selected_y = y;
                        selected_x = x;
                        selected_width = item_width;
                        selected_length = item_length;
                        selected_from_right = from_right;
                    }
                }
            }
        }
        if (!found) return false;
        UpdateFullSkyLines(lines, selected_x, selected_y,
                           selected_width, selected_length);
    }
    return true;
}

bool PackLegacyFragmentOrder(
    const RouteEvalContext& context, const cartype& vehicle,
    const std::vector<int>& order_indices,
    const std::vector<int>& quantities) {
    car route(vehicle);
    for (size_t position = 0; position < order_indices.size(); ++position) {
        orderdata fragment = context.share_orders[
            static_cast<size_t>(order_indices[position])];
        const int quantity = quantities[position];
        const double weight = quantity * static_cast<double>(fragment.weightpertuo);
        if (route.thiscapacity.loadleft + 1e-5 < weight) return false;
        const int packed = SkylineStrategy(route, fragment, quantity);
        if (packed < quantity) return false;
        fragment.tuo_last_packed = quantity;
        fragment.weight_last_packed = static_cast<float>(weight);
        route.UpdateCapacity(fragment, false);
    }
    return true;
}

bool BestPackingOrder(
    const RouteEvalContext& context,
    const cartype& vehicle,
    const std::vector<int>& order_indices,
    const std::vector<int>& quantities,
    bool enumerate_orders,
    std::vector<int>& best_order,
    int& skyline_attempts) {
    (void)enumerate_orders;
    std::vector<orderdata> manifest;
    for (size_t i=0;i<order_indices.size();++i) {
        auto item=context.share_orders[order_indices[i]];
        item.tuo_last_packed=quantities[i];
        item.weight_last_packed=quantities[i]*item.weightpertuo;
        manifest.push_back(item);
    }
    ++skyline_attempts;
    car packed;
    if (!ComboRepack(manifest, vehicle, packed)) return false;
    best_order.resize(order_indices.size());
    std::iota(best_order.begin(),best_order.end(),0);
    return true;
}

int MaximumReachableProjection(
    const RouteEvalContext& context,
    const cartype& vehicle,
    const std::vector<int>& order_indices,
    const std::vector<int>& quantities,
    bool transverse) {
    constexpr int scale = 100;
    const int container_length =
        static_cast<int>(std::lround(vehicle.length * scale));
    const int container_width =
        static_cast<int>(std::lround(vehicle.width * scale));
    const int limit = transverse ? container_width : container_length;
    std::vector<unsigned char> reachable(static_cast<size_t>(limit + 1), 0);
    reachable[0] = 1;
    for (size_t fragment = 0; fragment < order_indices.size(); ++fragment) {
        const auto& order = context.share_orders[
            static_cast<size_t>(order_indices[fragment])];
        const int item_length =
            static_cast<int>(std::lround(order.lengthpertuo * scale));
        const int item_width =
            static_cast<int>(std::lround(order.widthpertuo * scale));
        std::vector<int> choices;
        if (item_length <= container_length && item_width <= container_width) {
            choices.push_back(transverse ? item_width : item_length);
        }
        if (item_width <= container_length && item_length <= container_width) {
            const int rotated = transverse ? item_length : item_width;
            if (std::find(choices.begin(), choices.end(), rotated) ==
                    choices.end()) {
                choices.push_back(rotated);
            }
        }
        for (int copy = 0; copy < quantities[fragment]; ++copy) {
            const auto previous = reachable;
            for (int sum = 0; sum <= limit; ++sum) {
                if (!previous[static_cast<size_t>(sum)]) continue;
                for (const int value : choices) {
                    if (sum + value <= limit) {
                        reachable[static_cast<size_t>(sum + value)] = 1;
                    }
                }
            }
        }
    }
    for (int value = limit; value >= 0; --value) {
        if (reachable[static_cast<size_t>(value)]) return value;
    }
    return 0;
}

bool PassesProjectionAreaBound(
    const RouteEvalContext& context,
    const cartype& vehicle,
    const std::vector<int>& order_indices,
    const std::vector<int>& quantities) {
    constexpr int scale = 100;
    long long required_area = 0;
    for (size_t fragment = 0; fragment < order_indices.size(); ++fragment) {
        const auto& order = context.share_orders[
            static_cast<size_t>(order_indices[fragment])];
        const long long item_length =
            std::lround(order.lengthpertuo * scale);
        const long long item_width =
            std::lround(order.widthpertuo * scale);
        required_area += static_cast<long long>(quantities[fragment]) *
            item_length * item_width;
    }
    const long long maximum_width = MaximumReachableProjection(
        context, vehicle, order_indices, quantities, true);
    const long long maximum_length = MaximumReachableProjection(
        context, vehicle, order_indices, quantities, false);
    return required_area <= maximum_width * maximum_length;
}

}  // namespace

extern "C" {

POC_EXPORT void* route_context_create(
    const char* distance_path, const char* order_path, char* error,
    int error_capacity) {
    try {
        auto* context = new RouteEvalContext();
        std::string message;
        if (!LoadContext(*context, distance_path, order_path, message)) {
            delete context;
            WriteError(error, error_capacity, message);
            return nullptr;
        }
        return context;
    } catch (const std::exception& exception) {
        WriteError(error, error_capacity, exception.what());
        return nullptr;
    }
}

POC_EXPORT int route_context_order_count(const void* raw_context) {
    const auto* context =
        static_cast<const RouteEvalContext*>(raw_context);
    return context == nullptr
        ? -1
        : static_cast<int>(context->share_orders.size());
}

POC_EXPORT const char* route_context_order_id(
    const void* raw_context, int order_index) {
    const auto* context =
        static_cast<const RouteEvalContext*>(raw_context);
    if (context == nullptr || order_index < 0 ||
        order_index >= static_cast<int>(context->share_orders.size())) {
        return nullptr;
    }
    return context->share_orders[static_cast<size_t>(order_index)]
        .ordernum.c_str();
}

POC_EXPORT int route_context_evaluate(
    void* raw_context, const int* order_indices, const int* quantities,
    int fragment_count, int enumerate_packing_orders, double* route_cost,
    double* route_distance, float* vehicle_type, int* packing_order,
    int* skyline_attempts, char* error, int error_capacity) {
    auto* context = static_cast<RouteEvalContext*>(raw_context);
    if (context == nullptr || order_indices == nullptr ||
        quantities == nullptr || route_cost == nullptr ||
        route_distance == nullptr || vehicle_type == nullptr ||
        skyline_attempts == nullptr) {
        WriteError(error, error_capacity, "null argument");
        return 1;
    }
    if (fragment_count < 1 ||
        OrderCapExceeded(static_cast<size_t>(fragment_count))) {
        WriteError(error, error_capacity,
                   "fragment_count exceeds the max orders per vehicle");
        return 2;
    }

    try {
        std::vector<int> indices(order_indices,
                                 order_indices + fragment_count);
        std::vector<int> amounts(quantities,
                                 quantities + fragment_count);
        std::set<int> distinct_indices;
        double total_weight = 0.0;
        double total_area = 0.0;
        for (int i = 0; i < fragment_count; ++i) {
            const int index = indices[static_cast<size_t>(i)];
            const int quantity = amounts[static_cast<size_t>(i)];
            if (index < 0 ||
                index >= static_cast<int>(context->share_orders.size())) {
                WriteError(error, error_capacity,
                           "order index is out of range");
                return 3;
            }
            if (!distinct_indices.insert(index).second) {
                WriteError(error, error_capacity,
                           "duplicate order index in one route");
                return 4;
            }
            const auto& order =
                context->share_orders[static_cast<size_t>(index)];
            if (quantity <= 0 || quantity > order.tuonum) {
                WriteError(error, error_capacity,
                           "quantity is outside the original order range");
                return 5;
            }
            total_weight += quantity *
                static_cast<double>(order.weightpertuo);
            total_area += quantity *
                static_cast<double>(order.lengthpertuo) *
                static_cast<double>(order.widthpertuo);
        }

        const double distance =
            NearestNeighborDistance(*context, indices);
        if (!std::isfinite(distance)) {
            WriteError(error, error_capacity,
                       "missing direct distance for route");
            return 6;
        }

        bool feasible = false;
        double best_cost = std::numeric_limits<double>::infinity();
        float best_vehicle = 0.0f;
        std::vector<int> best_order;
        int attempts = 0;
        for (const auto& vehicle : context->vehicle_types) {
            if (total_weight > vehicle.maxload + 1e-5 ||
                total_area >
                    static_cast<double>(vehicle.length) * vehicle.width +
                        1e-5) {
                continue;
            }
            if (!PassesProjectionAreaBound(
                    *context, vehicle, indices, amounts)) {
                continue;
            }
            std::vector<int> candidate_order;
            if (!BestPackingOrder(
                    *context, vehicle, indices, amounts,
                    enumerate_packing_orders != 0, candidate_order,
                    attempts)) {
                continue;
            }
            const double cost =
                distance * vehicle.cost +
                500.0 * static_cast<double>(fragment_count - 1);
            if (!feasible || cost + 1e-7 < best_cost) {
                feasible = true;
                best_cost = cost;
                best_vehicle = vehicle.type;
                best_order = candidate_order;
            }
        }

        *skyline_attempts = attempts;
        if (!feasible) {
            context->last_detail = "route is not packable by any vehicle";
            WriteError(error, error_capacity, context->last_detail);
            return 7;
        }

        *route_cost = best_cost;
        *route_distance = distance;
        *vehicle_type = best_vehicle;
        if (packing_order != nullptr) {
            for (int i = 0; i < fragment_count; ++i) {
                packing_order[i] =
                    best_order[static_cast<size_t>(i)];
            }
        }

        std::ostringstream detail;
        detail << "vehicle=" << best_vehicle
               << ",distance=" << distance
               << ",cost=" << best_cost
               << ",weight=" << total_weight
               << ",area=" << total_area
               << ",skyline_attempts=" << attempts
               << ",packing_order=";
        for (size_t i = 0; i < best_order.size(); ++i) {
            if (i) detail << ",";
            const int position = best_order[i];
            detail << context->share_orders[
                static_cast<size_t>(
                    indices[static_cast<size_t>(position)])].ordernum
                   << "x"
                   << amounts[static_cast<size_t>(position)];
        }
        context->last_detail = detail.str();
        return 0;
    } catch (const std::exception& exception) {
        WriteError(error, error_capacity, exception.what());
        return 8;
    }
}

POC_EXPORT const char* route_context_last_detail(
    const void* raw_context) {
    const auto* context =
        static_cast<const RouteEvalContext*>(raw_context);
    return context == nullptr ? nullptr : context->last_detail.c_str();
}

POC_EXPORT int route_context_set_max_orders_per_vehicle(
    const void* raw_context, int limit) {
    if (raw_context == nullptr) return 1;
    if (limit < 0) return 2;
    g_max_orders_per_vehicle = limit;
    return 0;
}

POC_EXPORT void route_context_destroy(void* raw_context) {
    delete static_cast<RouteEvalContext*>(raw_context);
}

}  // extern "C"

extern "C" POC_EXPORT int route_context_distance_precision_bits() { return 64; }
