#include "combo_car.h"
#include <cstdlib>
// Process-local C ABI wrapper around LenovoPoc's verified PocEval routine.
//
// A context owns immutable input data.  PocEval itself uses mutable globals,
// so one context must be evaluated by one thread at a time.  Python uses one
// context per worker *process*, which gives safe parallel population scoring.

#ifdef _WIN32
#define POC_EXPORT POC_EXPORT
#else
#define POC_EXPORT __attribute__((visibility("default")))
#endif
#ifdef _WIN32
#define POC_EXPORT POC_EXPORT
#else
#define POC_EXPORT __attribute__((visibility("default")))
#endif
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
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "Problems.h"
#include "OrderData.h"
#include "car.h"
#include "PackingStrategy.h"
extern int g_dynamic_retype_enabled;
extern bool g_fast_context_bookkeeping;
void InitializeFastGeometry(const std::vector<distancedata>&, std::vector<orderdata>&);

namespace {

struct PocContext {
    std::vector<distancedata> distances;
    std::vector<orderdata> share_orders;
    std::vector<cartype> vehicle_types;
    int last_route_count = -1;
    int last_downgraded_routes = 0;
    int last_downsize_weight_rejects = 0;
    int last_downsize_area_rejects = 0;
    int last_downsize_skyline_checks = 0;
    int last_validation_errors = 0;
    int last_coverage_errors = 0;
    int last_weight_errors = 0;
    int last_packing_errors = 0;
    int last_order_limit_errors = 0;
    int last_dynamic_reuse_actions = 0;
    int last_dynamic_retype_actions = 0;
    int last_dynamic_open_actions = 0;
    int last_dynamic_candidates = 0;
    int last_dynamic_weight_rejects = 0;
    int last_dynamic_order_limit_rejects = 0;
    int last_dynamic_skyline_checks = 0;
    int last_dynamic_capacity_rejects = 0;
    int last_dynamic_aggregate_route_rejects = 0;
    int last_dynamic_cost_prunes = 0;
    int dynamic_cost_pruning_enabled = 1;
    int dynamic_retype_enabled = 1;
    int dynamic_beam_width = 1;
    int dynamic_beam_actions_per_state = 2;
    int last_dynamic_beam_states_expanded = 0;
    int last_dynamic_beam_peak_states = 1;
    int joint_pack_mode = 2;
    int joint_skyline_optimization = 4;
    int diagnostics_enabled = 1;
    long long last_joint_route_calls = 0;
    long long last_joint_route_successes = 0;
    long long last_joint_route_failures = 0;
    long long last_joint_primary_calls = 0;
    long long last_joint_primary_successes = 0;
    long long last_joint_primary_failures = 0;
    long long last_joint_block_orders_tested = 0;
    long long last_joint_pallet_calls = 0;
    long long last_joint_pallet_successes = 0;
    long long last_joint_pallet_failures = 0;
    long long last_joint_pallet_layout_attempts = 0;
    long long last_joint_skyline_cache_hits = 0;
    long long last_joint_skyline_cache_misses = 0;
    long long last_joint_primary_time_ns = 0;
    long long last_joint_pallet_time_ns = 0;
    std::string last_validation_detail;
    mutable std::string last_route_detail;
    mutable std::vector<car> pending_detail_cars;
    mutable bool detail_pending=false;
    double last_sequence_route_cost = 0.0;
    double last_nearest_neighbor_cost = 0.0;
    double last_stored_increment_cost = 0.0;
    std::string last_cost_audit_detail;
};

std::string FormatRouteDetail(const std::vector<car>& cars){
            std::ostringstream detail;
            for (size_t ri = 0; ri < cars.size(); ++ri) {
                const auto& car = cars[ri];
                double route_weight = 0.0, route_area = 0.0;
                for (const auto& order : car.orderseq) {
                    double qty = static_cast<double>(order.tuo_last_packed);
                    route_weight += order.weight_last_packed > 0
                        ? order.weight_last_packed
                        : qty * order.weightpertuo;
                    route_area += qty * order.lengthpertuo * order.widthpertuo;
                }
                double max_weight = car.thiscartype.maxload;
                double max_area = car.thiscartype.length * car.thiscartype.width;
                int wt_pct = static_cast<int>(route_weight / max_weight * 100 + 0.5);
                int ar_pct = static_cast<int>(route_area / max_area * 100 + 0.5);
                detail << "route=" << ri
                       << " vehicle=" << car.thiscartype.type
                       << " orders=" << car.orderseq.size()
                       << " wt=" << wt_pct << "%"
                       << " area=" << ar_pct << "%"
                       << " [";
                for (size_t oi = 0; oi < car.orderseq.size(); ++oi) {
                    if (oi) detail << ", ";
                    const auto& order = car.orderseq[oi];
                    detail << order.ordernum << "x" << order.tuo_last_packed;
                }
                detail << "]";
                if (ri + 1 < cars.size()) detail << "\n";
            }
            return detail.str();
}

double lookup_distance(const PocContext& context, const std::string& start,
                       const std::string& end) {
    for (const auto& distance : context.distances) {
        if (distance.start == start && distance.end == end) {
            return distance.distance;
        }
    }
    return std::numeric_limits<double>::infinity();
}

double route_sequence_distance(const PocContext& context, const car& route) {
    if (route.orderseq.empty()) return 0.0;
    std::string current = route.orderseq.front().start;
    double result = 0.0;
    for (const auto& order : route.orderseq) {
        const double leg = lookup_distance(context, current, order.end);
        if (!std::isfinite(leg)) return leg;
        result += leg;
        current = order.end;
    }
    return result;
}

double route_nearest_neighbor_distance(const PocContext& context, const car& route) {
    if (route.orderseq.empty()) return 0.0;
    std::string current = route.orderseq.front().start;
    std::vector<bool> visited(route.orderseq.size(), false);
    double result = 0.0;
    for (size_t step = 0; step < route.orderseq.size(); ++step) {
        size_t best_index = route.orderseq.size();
        double best_distance = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < route.orderseq.size(); ++i) {
            if (visited[i]) continue;
            const double candidate =
                lookup_distance(context, current, route.orderseq[i].end);
            if (candidate < best_distance) {
                best_distance = candidate;
                best_index = i;
            }
        }
        if (best_index == route.orderseq.size()) return best_distance;
        visited[best_index] = true;
        result += best_distance;
        current = route.orderseq[best_index].end;
    }
    return result;
}

void audit_route_costs(PocContext& context, const std::vector<car>& cars) {
    context.last_sequence_route_cost = 0.0;
    context.last_nearest_neighbor_cost = 0.0;
    context.last_stored_increment_cost = 0.0;
    std::ostringstream detail;
    for (size_t i = 0; i < cars.size(); ++i) {
        const auto& route = cars[i];
        std::set<std::string> distinct_orders;
        for (const auto& order : route.orderseq) distinct_orders.insert(order.ordernum);
        const double merge_fee =
            distinct_orders.empty() ? 0.0 : 500.0 * (distinct_orders.size() - 1);
        const double sequence_cost =
            route_sequence_distance(context, route) * route.thiscartype.cost + merge_fee;
        const double nearest_neighbor_cost =
            route_nearest_neighbor_distance(context, route) * route.thiscartype.cost + merge_fee;
        const double stored_cost =
            std::accumulate(route.order_cost.begin(), route.order_cost.end(), 0.0);
        context.last_sequence_route_cost += sequence_cost;
        context.last_nearest_neighbor_cost += nearest_neighbor_cost;
        context.last_stored_increment_cost += stored_cost;
        detail << "route=" << i
               << ",stored=" << stored_cost
               << ",sequence=" << sequence_cost
               << ",nearest_neighbor=" << nearest_neighbor_cost
               << ",delta_sequence=" << (stored_cost - sequence_cost)
               << ",delta_nn=" << (stored_cost - nearest_neighbor_cost);
        if (i + 1 < cars.size()) detail << "\n";
    }
    context.last_cost_audit_detail = detail.str();
}

void validate_routes(PocContext& context, const std::vector<car>& cars) {
    context.last_validation_errors = 0;
    context.last_coverage_errors = 0;
    context.last_weight_errors = 0;
    context.last_packing_errors = 0;
    context.last_order_limit_errors = 0;
    context.last_validation_detail.clear();

    std::map<std::string, int> expected_quantity;
    std::map<std::string, int> routed_quantity;
    for (const auto& order : context.share_orders) {
        expected_quantity[order.ordernum] += order.tuonum;
    }

    for (size_t route_index = 0; route_index < cars.size(); ++route_index) {
        const auto& route = cars[route_index];
        if (route.orderseq.empty()) {
            ++context.last_order_limit_errors;
            continue;
        }
        if (OrderCapExceeded(route.orderseq.size())) {
            ++context.last_order_limit_errors;
        }

        std::map<std::string, bool> distinct_orders;
        double route_weight = 0.0;
        car verifier(route.thiscartype);
        bool route_packable = true;
        for (size_t order_index = 0; order_index < route.orderseq.size(); ++order_index) {
            const auto& stored_order = route.orderseq[order_index];
            const int quantity = stored_order.tuo_last_packed;
            if (quantity <= 0) {
                route_packable = false;
                if (context.last_validation_detail.empty()) {
                    std::ostringstream detail;
                    detail << "route=" << route_index
                           << ",vehicle_type=" << route.thiscartype.type
                           << ",order_position=" << order_index
                           << ",ordernum=" << stored_order.ordernum
                           << ",invalid_quantity=" << quantity;
                    context.last_validation_detail = detail.str();
                }
                continue;
            }
            distinct_orders[stored_order.ordernum] = true;
            routed_quantity[stored_order.ordernum] += quantity;
            const double packed_weight = stored_order.weight_last_packed > 0
                ? stored_order.weight_last_packed
                : quantity * stored_order.weightpertuo;
            route_weight += packed_weight;

        }
        car packed_validation;
        route_packable = route_packable && ComboRepack(route.orderseq,route.thiscartype,packed_validation);
        if (OrderCapExceeded(distinct_orders.size())) {
            ++context.last_order_limit_errors;
        }
        if (route_weight > route.thiscartype.maxload + EPS) {
            ++context.last_weight_errors;
        }
        if (!route_packable) {
            ++context.last_packing_errors;
        }
    }

    for (const auto& [ordernum, quantity] : expected_quantity) {
        if (routed_quantity[ordernum] != quantity) {
            ++context.last_coverage_errors;
            std::ostringstream detail;
            detail << "coverage(ordernum=" << ordernum
                   << ",expected=" << quantity
                   << ",routed=" << routed_quantity[ordernum] << ")";
            if (!context.last_validation_detail.empty()) {
                context.last_validation_detail += ";";
            }
            context.last_validation_detail += detail.str();
        }
    }
    for (const auto& [ordernum, quantity] : routed_quantity) {
        if (expected_quantity.find(ordernum) == expected_quantity.end()) {
            ++context.last_coverage_errors;
            if (!context.last_validation_detail.empty()) {
                context.last_validation_detail += ";";
            }
            context.last_validation_detail += "unexpected_order(" + ordernum + ")";
        }
    }
    context.last_validation_errors =
        context.last_coverage_errors +
        context.last_weight_errors +
        context.last_packing_errors +
        context.last_order_limit_errors;
}

void write_error(char* error, int capacity, const std::string& message) {
    if (error != nullptr && capacity > 0) {
        std::strncpy(error, message.c_str(), static_cast<size_t>(capacity - 1));
        error[capacity - 1] = '\0';
    }
}

bool load_context(PocContext& ctx, const char* distance_path, const char* order_path,
                  std::string& error) {
    std::ifstream distance_file(distance_path);
    if (!distance_file) {
        error = "cannot open distance CSV";
        return false;
    }
    std::string line;
    std::getline(distance_file, line);  // header
    while (std::getline(distance_file, line)) {
        std::stringstream row(line);
        std::string start, end, distance_text;
        std::getline(row, start, ',');
        std::getline(row, end, ',');
        std::getline(row, distance_text, ',');
        if (start.empty() || end.empty() || distance_text.empty()) continue;
        distancedata d;
        d.start = start;
        d.end = end;
        d.distance = static_cast<float>(std::atof(distance_text.c_str()));
        ctx.distances.push_back(d);
        std::swap(d.start, d.end);  // PocEval expects both directions available.
        ctx.distances.push_back(d);
    }

    // Must remain byte-for-byte consistent with LenovoPoc/eval_stdin.cpp.
    ctx.vehicle_types.push_back({16.5f, 16.1f, 2.5f, 27000, 10});
    ctx.vehicle_types.push_back({12.5f, 12.1f, 2.5f, 24000, 9});
    ctx.vehicle_types.push_back({ 9.6f,  9.1f, 2.3f, 14000, 6.5f});
    ctx.vehicle_types.push_back({ 7.6f,  7.2f, 2.3f,  8000, 5.5f});

    std::ifstream order_file(order_path);
    if (!order_file) {
        error = "cannot open order CSV";
        return false;
    }
    std::getline(order_file, line);  // header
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
        order.weightpertuo = static_cast<float>(std::atof(fields[7].c_str()));
        order.lengthpertuo = static_cast<float>(std::atof(fields[8].c_str()));
        order.widthpertuo = static_cast<float>(std::atof(fields[9].c_str()));
        order.carshareflag = (fields[10] == "1");
        order.Initial(ctx.vehicle_types[0]);
        if (order.carshareflag) ctx.share_orders.push_back(order);
    }
    if (ctx.share_orders.empty()) {
        error = "the order CSV contains no shareable orders";
        return false;
    }
    InitializeFastGeometry(ctx.distances, ctx.share_orders);
    return true;
}

bool valid_permutation(const int* permutation, int n) {
    std::vector<bool> seen(static_cast<size_t>(n), false);
    for (int i = 0; i < n; ++i) {
        if (permutation[i] < 0 || permutation[i] >= n || seen[permutation[i]]) return false;
        seen[permutation[i]] = true;
    }
    return true;
}

}  // namespace

extern "C" {

POC_EXPORT void* poc_context_create(const char* distance_path, const char* order_path,
                                                char* error, int error_capacity) {
    try {
        auto* context = new PocContext();
        std::string message;
        if (!load_context(*context, distance_path, order_path, message)) {
            delete context;
            write_error(error, error_capacity, message);
            return nullptr;
        }
        return context;
    } catch (const std::exception& ex) {
        write_error(error, error_capacity, ex.what());
        return nullptr;
    }
}

POC_EXPORT int poc_context_share_order_count(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : static_cast<int>(context->share_orders.size());
}

POC_EXPORT int poc_context_set_dynamic_cost_pruning(
    void* raw_context, int enabled) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr) return 1;
    context->dynamic_cost_pruning_enabled = enabled == 0 ? 0 : 1;
    return 0;
}

POC_EXPORT int poc_context_set_dynamic_retype(
    void* raw_context, int enabled) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr) return 1;
    context->dynamic_retype_enabled = enabled == 0 ? 0 : 1;
    return 0;
}

POC_EXPORT int poc_context_set_dynamic_beam(
    void* raw_context, int beam_width, int actions_per_state) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr || beam_width < 1 || actions_per_state < 1) {
        return 1;
    }
    context->dynamic_beam_width = beam_width;
    context->dynamic_beam_actions_per_state = actions_per_state;
    return 0;
}

POC_EXPORT int poc_context_set_joint_pack_mode(
    void* raw_context, int mode) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr || mode < 0 || mode > 3) return 1;
    context->joint_pack_mode = mode;
    return 0;
}

POC_EXPORT int poc_context_set_joint_skyline_optimization(
    void* raw_context, int level) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr || level < 0 || level > 4) return 1;
    context->joint_skyline_optimization = level;
    return 0;
}

POC_EXPORT int poc_context_set_diagnostics(
    void* raw_context, int enabled) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr) return 1;
    context->diagnostics_enabled = enabled == 0 ? 0 : 1;
    return 0;
}

POC_EXPORT int poc_context_evaluate(void* raw_context, const int* permutation, int n,
                                                 double* cost, char* error, int error_capacity) {
    auto* context = static_cast<PocContext*>(raw_context);
    if (context == nullptr || permutation == nullptr || cost == nullptr) {
        write_error(error, error_capacity, "null context, permutation, or result pointer");
        return 1;
    }
    const int expected = static_cast<int>(context->share_orders.size());
    if (n != expected || !valid_permutation(permutation, n)) {
        write_error(error, error_capacity, "permutation is not a bijection over shareable orders");
        return 2;
    }
    try {
        g_dynamic_cost_pruning_enabled =
            context->dynamic_cost_pruning_enabled;
        g_dynamic_retype_enabled =
            context->dynamic_retype_enabled;
        g_dynamic_beam_width = context->dynamic_beam_width;
        g_dynamic_beam_actions_per_state =
            context->dynamic_beam_actions_per_state;
        g_joint_pack_mode = context->joint_pack_mode;
        g_joint_skyline_optimization = context->joint_skyline_optimization;
        std::vector<int> copy(permutation, permutation + n);
        std::vector<car> cars;
        std::map<std::string, car> order_to_car;
        // The C ABI uses cars directly and never reads order_to_car. In this
        // greedy mode-2 path no action reads the legacy unfinished-order list.
        g_fast_context_bookkeeping = context->joint_pack_mode==2 && context->dynamic_beam_width==1 &&
            context->dynamic_cost_pruning_enabled!=0 && std::getenv("FDPR_FAST_UNUSED_BOOKKEEPING") &&
            std::string(std::getenv("FDPR_FAST_UNUSED_BOOKKEEPING"))=="1";
        *cost = PocEvalFastInput(copy.data(), n, cars, context->distances, context->share_orders,
                        context->vehicle_types, order_to_car);
        g_fast_context_bookkeeping = false;
        context->last_route_count = static_cast<int>(cars.size());

        if (context->diagnostics_enabled != 0 || std::getenv("EQ_EVENTS")) {
            // Human-readable route detail, validation replay, and route-cost
            // audits are intentionally excluded from search-time evaluation.
            // They do not contribute to PocEval's returned objective value.
            const bool lazy=context->diagnostics_enabled==0 && std::getenv("FDPR_FAST_LAZY_DETAIL") &&
                std::string(std::getenv("FDPR_FAST_LAZY_DETAIL"))=="1";
            context->detail_pending=lazy;
            if(lazy){
                context->pending_detail_cars=std::move(cars);
                context->last_route_detail.clear();
            }else{
                context->pending_detail_cars.clear();
                context->last_route_detail=FormatRouteDetail(cars);
            }
            if(context->diagnostics_enabled != 0){validate_routes(*context, cars);audit_route_costs(*context, cars);}
        } else {
            context->detail_pending=false;context->pending_detail_cars.clear();
            context->last_route_detail.clear();
            context->last_validation_detail.clear();
            context->last_cost_audit_detail.clear();
            context->last_validation_errors = -1;
            context->last_coverage_errors = -1;
            context->last_weight_errors = -1;
            context->last_packing_errors = -1;
            context->last_order_limit_errors = -1;
            context->last_sequence_route_cost = 0.0;
            context->last_nearest_neighbor_cost = 0.0;
            context->last_stored_increment_cost = 0.0;
        }
        context->last_dynamic_reuse_actions = g_dynamic_reuse_actions;
        context->last_dynamic_retype_actions = g_dynamic_retype_actions;
        context->last_dynamic_open_actions = g_dynamic_open_actions;
        context->last_dynamic_candidates = g_dynamic_candidates;
        context->last_dynamic_weight_rejects = g_dynamic_weight_rejects;
        context->last_dynamic_order_limit_rejects =
            g_dynamic_order_limit_rejects;
        context->last_dynamic_skyline_checks = g_dynamic_skyline_checks;
        context->last_dynamic_capacity_rejects =
            g_dynamic_capacity_rejects;
        context->last_dynamic_aggregate_route_rejects =
            g_dynamic_aggregate_route_rejects;
        context->last_dynamic_cost_prunes = g_dynamic_cost_prunes;
        context->last_dynamic_beam_states_expanded =
            g_dynamic_beam_states_expanded;
        context->last_dynamic_beam_peak_states =
            g_dynamic_beam_peak_states;
        context->last_joint_route_calls = g_joint_route_calls;
        context->last_joint_route_successes = g_joint_route_successes;
        context->last_joint_route_failures = g_joint_route_failures;
        context->last_joint_primary_calls = g_joint_primary_calls;
        context->last_joint_primary_successes = g_joint_primary_successes;
        context->last_joint_primary_failures = g_joint_primary_failures;
        context->last_joint_block_orders_tested =
            g_joint_block_orders_tested;
        context->last_joint_pallet_calls = g_joint_pallet_calls;
        context->last_joint_pallet_successes = g_joint_pallet_successes;
        context->last_joint_pallet_failures = g_joint_pallet_failures;
        context->last_joint_pallet_layout_attempts =
            g_joint_pallet_layout_attempts;
        context->last_joint_skyline_cache_hits =
            g_joint_skyline_cache_hits;
        context->last_joint_skyline_cache_misses =
            g_joint_skyline_cache_misses;
        context->last_joint_primary_time_ns = g_joint_primary_time_ns;
        context->last_joint_pallet_time_ns = g_joint_pallet_time_ns;
#ifdef FINAL_SKYLINE_DOWNSIZE
        context->last_downgraded_routes = g_last_downgraded_routes;
        context->last_downsize_weight_rejects = g_last_downsize_weight_rejects;
        context->last_downsize_area_rejects = g_last_downsize_area_rejects;
        context->last_downsize_skyline_checks = g_last_downsize_skyline_checks;
#endif
        return 0;
    } catch (const std::exception& ex) {
        g_fast_context_bookkeeping = false;
        write_error(error, error_capacity, ex.what());
        return 3;
    }
}

POC_EXPORT int poc_context_last_route_count(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_route_count;
}

POC_EXPORT int poc_context_last_downgraded_routes(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_downgraded_routes;
}

POC_EXPORT int poc_context_last_downsize_weight_rejects(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_downsize_weight_rejects;
}

POC_EXPORT int poc_context_last_downsize_area_rejects(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_downsize_area_rejects;
}

POC_EXPORT int poc_context_last_downsize_skyline_checks(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_downsize_skyline_checks;
}

POC_EXPORT int poc_context_last_validation_errors(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_validation_errors;
}

POC_EXPORT int poc_context_last_coverage_errors(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_coverage_errors;
}

POC_EXPORT int poc_context_last_weight_errors(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_weight_errors;
}

POC_EXPORT int poc_context_last_packing_errors(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_packing_errors;
}

POC_EXPORT int poc_context_last_order_limit_errors(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_order_limit_errors;
}

POC_EXPORT int poc_context_last_dynamic_reuse_actions(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_reuse_actions;
}

POC_EXPORT int poc_context_last_dynamic_retype_actions(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_retype_actions;
}

POC_EXPORT int poc_context_last_dynamic_open_actions(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_open_actions;
}

POC_EXPORT int poc_context_last_dynamic_candidates(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_candidates;
}

POC_EXPORT int poc_context_last_dynamic_weight_rejects(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_weight_rejects;
}

POC_EXPORT int poc_context_last_dynamic_order_limit_rejects(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_order_limit_rejects;
}

POC_EXPORT int poc_context_last_dynamic_skyline_checks(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_skyline_checks;
}

POC_EXPORT int poc_context_last_dynamic_capacity_rejects(
    const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_capacity_rejects;
}

POC_EXPORT int poc_context_last_dynamic_aggregate_route_rejects(
    const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr
        ? -1
        : context->last_dynamic_aggregate_route_rejects;
}

POC_EXPORT int poc_context_last_dynamic_cost_prunes(
    const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1 : context->last_dynamic_cost_prunes;
}

POC_EXPORT int poc_context_last_dynamic_beam_states_expanded(
    const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr
        ? -1
        : context->last_dynamic_beam_states_expanded;
}

POC_EXPORT int poc_context_last_dynamic_beam_peak_states(
    const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr
        ? -1
        : context->last_dynamic_beam_peak_states;
}

#define JOINT_STAT_EXPORT(name) \
POC_EXPORT long long poc_context_last_##name( \
    const void* raw_context) { \
    const auto* context = static_cast<const PocContext*>(raw_context); \
    return context == nullptr ? -1 : context->last_##name; \
}

JOINT_STAT_EXPORT(joint_route_calls)
JOINT_STAT_EXPORT(joint_route_successes)
JOINT_STAT_EXPORT(joint_route_failures)
JOINT_STAT_EXPORT(joint_primary_calls)
JOINT_STAT_EXPORT(joint_primary_successes)
JOINT_STAT_EXPORT(joint_primary_failures)
JOINT_STAT_EXPORT(joint_block_orders_tested)
JOINT_STAT_EXPORT(joint_pallet_calls)
JOINT_STAT_EXPORT(joint_pallet_successes)
JOINT_STAT_EXPORT(joint_pallet_failures)
JOINT_STAT_EXPORT(joint_pallet_layout_attempts)
JOINT_STAT_EXPORT(joint_skyline_cache_hits)
JOINT_STAT_EXPORT(joint_skyline_cache_misses)
JOINT_STAT_EXPORT(joint_primary_time_ns)
JOINT_STAT_EXPORT(joint_pallet_time_ns)

#undef JOINT_STAT_EXPORT

POC_EXPORT const char* poc_context_last_validation_detail(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? "" : context->last_validation_detail.c_str();
}

POC_EXPORT const char* poc_context_last_route_detail(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    if(context && context->detail_pending){
        context->last_route_detail=FormatRouteDetail(context->pending_detail_cars);
        context->detail_pending=false;
    }
    return context == nullptr ? "" : context->last_route_detail.c_str();
}

POC_EXPORT double poc_context_last_sequence_route_cost(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1.0 : context->last_sequence_route_cost;
}

POC_EXPORT double poc_context_last_nearest_neighbor_cost(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1.0 : context->last_nearest_neighbor_cost;
}

POC_EXPORT double poc_context_last_stored_increment_cost(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? -1.0 : context->last_stored_increment_cost;
}

POC_EXPORT const char* poc_context_last_cost_audit_detail(const void* raw_context) {
    const auto* context = static_cast<const PocContext*>(raw_context);
    return context == nullptr ? "" : context->last_cost_audit_detail.c_str();
}

POC_EXPORT int poc_context_set_max_orders_per_vehicle(
    const void* raw_context, int limit) {
    if (raw_context == nullptr) return 1;
    if (limit < 0) return 2;
    g_max_orders_per_vehicle = limit;
    return 0;
}

POC_EXPORT void poc_context_destroy(void* raw_context) {
    delete static_cast<PocContext*>(raw_context);
}

}  // extern "C"


extern unsigned long long g_route_failure_mask_skips;
extern "C" POC_EXPORT unsigned long long poc_route_failure_mask_skips(){return g_route_failure_mask_skips;}
