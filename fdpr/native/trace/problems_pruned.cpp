#include "combo_car.h"
#include <fstream>
#include <cstdlib>
#include <iostream>
#include <algorithm>
#include <array>
#include <vector>
#include <string>
#include <numeric>
#include <limits>
#include <set>
#include <tuple>
#include <unordered_map>
#include <cstring>
#include "Problems.h"
#include <chrono>   // 锟斤拷锟斤拷锟斤拷锟斤拷募锟绞蓖凤拷募锟?
#include <iomanip>  // 锟斤拷锟节革拷式锟斤拷锟斤拷锟?
#include <iostream> // 锟斤拷锟斤拷锟绞憋拷锟较?
// 锟斤拷锟斤拷锟绞憋拷锟斤拷捅锟斤拷锟斤拷锟斤拷蚧锟斤拷锟?
using Clock = std::chrono::high_resolution_clock;
using TimePoint = std::chrono::time_point<Clock>;
using DurationMs = std::chrono::duration<double, std::milli>; // 锟斤拷锟诫级锟斤拷时

std::vector<double> mean_cost;
double min_cost = 1000000;
double select_1 = 1.0;
double select_2 = 1.0;
double select_3 = 1.0;
double select_4 = 1.0;
int count1 = 0;
int count2 = 0;
int count3 = 0;
int Gen_now = 0;
int g_dynamic_reuse_actions = 0;
int g_dynamic_retype_actions = 0;

int g_dynamic_retype_enabled = 1;
int g_dynamic_open_actions = 0;
int g_dynamic_candidates = 0;
int g_dynamic_weight_rejects = 0;
int g_dynamic_order_limit_rejects = 0;
int g_max_orders_per_vehicle = 4;
int g_dynamic_skyline_checks = 0;
int g_dynamic_capacity_rejects = 0;
int g_dynamic_aggregate_route_rejects = 0;
int g_dynamic_cost_prunes = 0;
int g_dynamic_cost_pruning_enabled = 1;
int g_dynamic_beam_width = 1;
int g_dynamic_beam_actions_per_state = 2;
int g_dynamic_beam_states_expanded = 0;
int g_dynamic_beam_peak_states = 1;
int g_dynamic_proposals_generated = 0;
int g_dynamic_proposal_actions = 0;
// 0: all order-block permutations + pallet fallback
// 1: legacy incremental Skyline once + pallet fallback
// 2: pure global-pallet Skyline
// 3: legacy incremental Skyline once, without fallback
// This experimental DLL defaults to pure global-pallet Skyline and the
// untouched-kernel exact-input cache. Both remain runtime-configurable.
int g_joint_pack_mode = 2;
int g_joint_skyline_optimization = 4;
long long g_joint_route_calls = 0;
long long g_joint_route_successes = 0;
long long g_joint_route_failures = 0;
long long g_joint_primary_calls = 0;
long long g_joint_primary_successes = 0;
long long g_joint_primary_failures = 0;
long long g_joint_block_orders_tested = 0;
long long g_joint_pallet_calls = 0;
long long g_joint_pallet_successes = 0;
long long g_joint_pallet_failures = 0;
long long g_joint_pallet_layout_attempts = 0;
long long g_joint_skyline_cache_hits = 0;
long long g_joint_skyline_cache_misses = 0;
long long g_joint_primary_time_ns = 0;
long long g_joint_pallet_time_ns = 0;
std::vector<orderdata> g_unfinishedOrders;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
std::unordered_set<std::string> g_premergeReservedOrders;
#endif

bool comp(const orderdata& a, const orderdata& b) {
	return a.priority < b.priority;
}

double GetDistance(
	const string& start,
	const string& end,
	const vector<distancedata>& DistanceVec);

namespace {

enum class DynamicVehicleActionKind {
	Reuse,
	Retype,
	OpenNew
};

struct DynamicVehicleAction {
	DynamicVehicleActionKind kind = DynamicVehicleActionKind::OpenNew;
	size_t route_index = std::numeric_limits<size_t>::max();
	double delta_cost = std::numeric_limits<double>::infinity();
	car resulting_route;
	bool feasible = false;
	bool lookahead_proposal = false;
};

struct DynamicVehicleCandidate {
	DynamicVehicleActionKind kind = DynamicVehicleActionKind::OpenNew;
	size_t route_index = std::numeric_limits<size_t>::max();
	cartype target_type{};
	double delta_cost = std::numeric_limits<double>::infinity();
	size_t ordinal = 0;
};

bool SameVehicleType(const cartype& left, const cartype& right) {
	return std::abs(left.type - right.type) < 1e-5;
}

int StoredQuantity(const orderdata& order) {
	return order.tuo_last_packed > 0 ? order.tuo_last_packed : order.tuonum;
}

double StoredWeight(const orderdata& order, int quantity) {
	return order.weight_last_packed > 0
		? order.weight_last_packed
		: quantity * order.weightpertuo;
}

double StoredArea(const orderdata& order, int quantity) {
	return static_cast<double>(quantity) *
		static_cast<double>(order.lengthpertuo) *
		static_cast<double>(order.widthpertuo);
}

double RouteStoredWeight(const car& route) {
	double total = 0.0;
	for (const auto& stored : route.orderseq) {
		const int quantity = StoredQuantity(stored);
		total += StoredWeight(stored, quantity);
	}
	return total;
}

double RouteStoredArea(const car& route) {
	double total = 0.0;
	for (const auto& stored : route.orderseq) {
		const int quantity = StoredQuantity(stored);
		total += StoredArea(stored, quantity);
	}
	return total;
}

bool PalletFitsVehicleInEitherOrientation(
	const orderdata& order,
	const cartype& target)
{
	const double length = order.package_length;
	const double width = order.package_width;
	return (length <= target.length + 1e-5 &&
			width <= target.width + 1e-5) ||
		(width <= target.length + 1e-5 &&
			length <= target.width + 1e-5);
}

bool PassesAggregateCapacity(
	double route_weight,
	double route_area,
	const car& route,
	const cartype& target,
	const orderdata& order,
	int quantity)
{
	if (!PalletFitsVehicleInEitherOrientation(order, target)) return false;
	for (const auto& stored : route.orderseq) {
		if (!PalletFitsVehicleInEitherOrientation(stored, target)) return false;
	}
	const double total_weight = route_weight +
		static_cast<double>(quantity) * order.weightpertuo;
	const double total_area = route_area + StoredArea(order, quantity);
	const double target_area =
		static_cast<double>(target.length) * target.width;
	return total_weight <= static_cast<double>(target.maxload) + 1e-5 &&
		total_area <= target_area + 1e-5;
}

bool PassesAggregateCapacity(
	const car& route,
	const cartype& target,
	const orderdata& order,
	int quantity)
{
	return PassesAggregateCapacity(
		RouteStoredWeight(route), RouteStoredArea(route),
		route, target, order, quantity);
}

car MakeCostOnlyRoute(
	const car& route,
	const cartype& target,
	const orderdata& order,
	int quantity)
{
	car result = route;
	result.thiscartype = target;
	orderdata fragment = order;
	fragment.tuo_last_packed = quantity;
	fragment.weight_last_packed = static_cast<int>(
		static_cast<double>(quantity) * order.weightpertuo);
	result.orderseq.push_back(fragment);
	return result;
}

double DynamicRouteCost(
	const car& route,
	const vector<distancedata>& DistanceVec)
{
	if (route.orderseq.empty()) return 0.0;

	string current = route.orderseq.front().start;
	vector<bool> visited(route.orderseq.size(), false);
	set<string> distinct_orders;
	double distance = 0.0;

	for (size_t step = 0; step < route.orderseq.size(); ++step) {
		size_t best_index = route.orderseq.size();
		double best_distance = std::numeric_limits<double>::infinity();
		for (size_t index = 0; index < route.orderseq.size(); ++index) {
			if (visited[index]) continue;
			const double candidate =
				GetDistance(DistanceVec, current, route.orderseq[index].end);
			if (candidate < best_distance) {
				best_distance = candidate;
				best_index = index;
			}
		}
		if (best_index == route.orderseq.size() ||
			!std::isfinite(best_distance)) {
			return std::numeric_limits<double>::infinity();
		}
		visited[best_index] = true;
		distance += best_distance;
		current = route.orderseq[best_index].end;
		distinct_orders.insert(route.orderseq[best_index].ordernum);
	}

	const double merge_fee = distinct_orders.empty()
		? 0.0
		: 500.0 * static_cast<double>(distinct_orders.size() - 1);
	return distance * route.thiscartype.cost + merge_fee;
}

// A pallet reference is deliberately independent of the order-block state in
// the frozen Skyline implementation.  It lets a failed block packing be
// retried after all pallets on the route have been released.
struct JointPallet {
	size_t source_position = 0;
	double area = 0.0;
	double length = 0.0;
	double width = 0.0;
};

struct JointSkyLine {
	double y = 0.0;
	double x1 = 0.0;
	double x2 = 0.0;
};

struct JointPackingCacheEntry {
	bool feasible = false;
	vector<JointSkyLine> final_lines;
};

struct JointPackingCacheFragment {
	float length = 0.0f;
	float width = 0.0f;
	int quantity = 0;
};

constexpr size_t kMaxJointPackingFragments = 4;

struct JointPackingCacheKey {
	int optimization = 0;
	int pack_mode = 0;
	float vehicle_length = 0.0f;
	float vehicle_width = 0.0f;
	int fragment_count = 0;
	std::array<JointPackingCacheFragment, kMaxJointPackingFragments> fragments{};

	bool operator==(const JointPackingCacheKey& other) const {
		if (optimization != other.optimization ||
			pack_mode != other.pack_mode ||
			vehicle_length != other.vehicle_length ||
			vehicle_width != other.vehicle_width ||
			fragment_count != other.fragment_count) {
			return false;
		}
		for (size_t i = 0; i < fragments.size(); ++i) {
			if (fragments[i].length != other.fragments[i].length ||
				fragments[i].width != other.fragments[i].width ||
				fragments[i].quantity != other.fragments[i].quantity) {
				return false;
			}
		}
		return true;
	}
};

inline void JointHashCombine(size_t& seed, size_t value) {
	seed ^= value + static_cast<size_t>(0x9e3779b9U) + (seed << 6) + (seed >> 2);
}

struct JointPackingCacheKeyHash {
	size_t operator()(const JointPackingCacheKey& key) const {
		size_t result = 0;
		JointHashCombine(result, std::hash<int>{}(key.optimization));
		JointHashCombine(result, std::hash<int>{}(key.pack_mode));
		JointHashCombine(result, std::hash<float>{}(key.vehicle_length));
		JointHashCombine(result, std::hash<float>{}(key.vehicle_width));
		JointHashCombine(result, std::hash<int>{}(key.fragment_count));
		for (const auto& fragment : key.fragments) {
			JointHashCombine(result, std::hash<float>{}(fragment.length));
			JointHashCombine(result, std::hash<float>{}(fragment.width));
			JointHashCombine(result, std::hash<int>{}(fragment.quantity));
		}
		return result;
	}
};

struct JointPackingManifestSummary {
	JointPackingCacheKey key;
	double total_weight = 0.0;
	double total_area = 0.0;
	int total_pallets = 0;
	bool valid_quantities = true;
	bool cacheable = true;
};

// This cache records only the deterministic result of this exact Skyline
// heuristic for an identical ordered manifest and vehicle geometry. A cached
// failure is deliberately not treated as a mathematical packing proof.
std::unordered_map<JointPackingCacheKey, JointPackingCacheEntry,
	JointPackingCacheKeyHash> g_joint_packing_cache;
// The IDPSO evaluator normally runs many worker processes. Keep the cache
// bounded per process so aggregate memory remains predictable.
constexpr size_t kJointPackingCacheLimit = 32768;

JointPackingManifestSummary SummarizeJointPackingManifest(
	const vector<orderdata>& manifest,
	const cartype& target)
{
	JointPackingManifestSummary summary;
	summary.key.optimization = g_joint_skyline_optimization;
	summary.key.pack_mode = g_joint_pack_mode;
	summary.key.vehicle_length = target.length;
	summary.key.vehicle_width = target.width;
	summary.key.fragment_count = static_cast<int>(manifest.size());
	summary.cacheable = manifest.size() <= kMaxJointPackingFragments;
	for (size_t i = 0; i < manifest.size(); ++i) {
		const auto& fragment = manifest[i];
		const int quantity = StoredQuantity(fragment);
		if (quantity <= 0) summary.valid_quantities = false;
		summary.total_pallets += std::max(0, quantity);
		summary.total_weight += StoredWeight(fragment, quantity);
		summary.total_area += StoredArea(fragment, quantity);
		if (i < kMaxJointPackingFragments) {
			// The full-pallet Skyline consumes pallet dimensions, not package
			// dimensions. These fields therefore describe its exact geometry.
			summary.key.fragments[i] = {
				fragment.lengthpertuo, fragment.widthpertuo, quantity
			};
		}
	}
	return summary;
}

void MergeJointSkyLines(vector<JointSkyLine>& lines) {
	vector<JointSkyLine> merged;
	merged.reserve(lines.size());
	for (const auto& line : lines) {
		if (line.x2 - line.x1 <= 1e-9) continue;
		if (!merged.empty() &&
			std::abs(merged.back().y - line.y) <= 1e-9 &&
			std::abs(merged.back().x2 - line.x1) <= 1e-9) {
			merged.back().x2 = line.x2;
		}
		else {
			merged.push_back(line);
		}
	}
	lines.swap(merged);
}

double JointPlacementHeight(
	const vector<JointSkyLine>& lines,
	double x,
	double item_width,
	double vehicle_width)
{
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

double JointPlacementHeightLocal(
	const vector<JointSkyLine>& lines,
	double x,
	double item_width,
	double vehicle_width)
{
	if (x < -1e-9 || x + item_width > vehicle_width + 1e-9) {
		return std::numeric_limits<double>::infinity();
	}
	const double right = x + item_width;
	// Lines are kept in x order. Find the first segment whose right endpoint
	// can overlap x, then stop as soon as the left endpoint reaches right.
	auto first = std::lower_bound(
		lines.begin(), lines.end(), x + 1e-9,
		[](const JointSkyLine& line, double boundary) {
			return line.x2 <= boundary;
		});
	double y = 0.0;
	for (auto it = first;
		it != lines.end() && it->x1 < right - 1e-9;
		++it) {
		y = std::max(y, it->y);
	}
	return y;
}

void UpdateJointSkyLines(
	vector<JointSkyLine>& lines,
	double x,
	double y,
	double item_width,
	double item_length)
{
	const double right = x + item_width;
	vector<JointSkyLine> updated;
	updated.reserve(lines.size() + 1);
	for (const auto& line : lines) {
		if (line.x2 <= x + 1e-9 || line.x1 >= right - 1e-9) {
			updated.push_back(line);
			continue;
		}
		if (line.x1 < x - 1e-9) updated.push_back({ line.y, line.x1, x });
		if (line.x2 > right + 1e-9) updated.push_back({ line.y, right, line.x2 });
	}
	const JointSkyLine inserted{ y + item_length, x, right };
	if (g_joint_skyline_optimization == 0 ||
		g_joint_skyline_optimization == 4) {
		updated.push_back(inserted);
		std::sort(
			updated.begin(), updated.end(),
			[](const JointSkyLine& left, const JointSkyLine& right_line) {
				return left.x1 < right_line.x1;
			});
	}
	else {
		// Equivalent to appending followed by stable_sort: place the new segment
		// after every existing segment with the same x1.
		auto position = std::upper_bound(
			updated.begin(), updated.end(), inserted.x1,
			[](double value, const JointSkyLine& line) {
				return value < line.x1;
			});
		updated.insert(position, inserted);
	}
	lines.swap(updated);
	MergeJointSkyLines(lines);
}

bool PackJointPallets(
	const vector<JointPallet>& pallets,
	double vehicle_length,
	double vehicle_width,
	bool globally_rotated,
	vector<JointSkyLine>& final_lines)
{
	vector<JointSkyLine> lines{ { 0.0, 0.0, vehicle_width } };
	lines.reserve(pallets.size() + 1);
	for (const auto& pallet : pallets) {
		const double base_length =
			globally_rotated ? pallet.width : pallet.length;
		const double base_width =
			globally_rotated ? pallet.length : pallet.width;
		bool found = false;
		double selected_x = 0.0;
		double selected_y = std::numeric_limits<double>::infinity();
		double selected_width = 0.0;
		double selected_length = 0.0;
		bool selected_from_right = true;

		bool globally_optimal_choice_found = false;
		for (const auto& line : lines) {
			for (int side = 0; side < 2; ++side) {
				for (int rotation = 0; rotation < 2; ++rotation) {
					const double item_width =
						rotation ? base_length : base_width;
					const double item_length =
						rotation ? base_width : base_length;
					const bool from_right = side == 1;
					const double anchor = from_right ? line.x2 : line.x1;
					const double x = from_right
						? anchor - item_width
						: anchor;
					const bool use_local_scan =
						g_joint_skyline_optimization >= 1 &&
						g_joint_skyline_optimization <= 3;
					const double y = !use_local_scan
						? JointPlacementHeight(
							lines, x, item_width, vehicle_width)
						: JointPlacementHeightLocal(
							lines, x, item_width, vehicle_width);
					if (!std::isfinite(y) ||
						y + item_length > vehicle_length + 1e-9) {
						continue;
					}
					if (!found || y + 1e-9 < selected_y ||
						(std::abs(y - selected_y) <= 1e-9 &&
							!from_right && selected_from_right)) {
						found = true;
						selected_x = x;
						selected_y = y;
						selected_width = item_width;
						selected_length = item_length;
						selected_from_right = from_right;
						// y=0 is the global minimum. The baseline tie rule keeps
						// the first left-anchored candidate at that height.
						if ((g_joint_skyline_optimization == 2 ||
							g_joint_skyline_optimization == 3) &&
							selected_y <= 1e-9 && !selected_from_right) {
							globally_optimal_choice_found = true;
							break;
						}
					}
					if (globally_optimal_choice_found) break;
				}
				if (globally_optimal_choice_found) break;
			}
		}
		if (!found) return false;
		UpdateJointSkyLines(
			lines, selected_x, selected_y,
			selected_width, selected_length);
	}
	final_lines = std::move(lines);
	return true;
}

bool TryFrozenBlockRepack(
	const vector<orderdata>& manifest,
	const cartype& target,
	car& repacked,
	bool enumerate_permutations)
{
	vector<size_t> permutation(manifest.size());
	std::iota(permutation.begin(), permutation.end(), 0);
	do {
		++g_joint_block_orders_tested;
		car trial(target);
		bool feasible = true;
		for (const size_t position : permutation) {
			orderdata fragment = manifest[position];
			const int quantity = StoredQuantity(fragment);
			const double weight = StoredWeight(fragment, quantity);
			if (quantity <= 0 ||
				trial.thiscapacity.loadleft + 1e-5 < weight) {
				++g_dynamic_weight_rejects;
				feasible = false;
				break;
			}
			++g_dynamic_skyline_checks;
			const int packed = SkylineStrategy(trial, fragment, quantity);
			if (packed < quantity) {
				feasible = false;
				break;
			}
			fragment.tuo_last_packed = quantity;
			fragment.weight_last_packed = static_cast<float>(weight);
			trial.UpdateCapacity(fragment, false);
		}
		if (feasible) {
			// Packing order and visiting order are separate decisions.  Preserve
			// the decoder's manifest; DynamicRouteCost performs its own NN tour.
			trial.orderseq = manifest;
			repacked = std::move(trial);
			return true;
		}
	} while (enumerate_permutations &&
		std::next_permutation(permutation.begin(), permutation.end()));
	return false;
}

bool TryLegacyIncrementalAppend(
	const car& source,
	const cartype& target,
	const orderdata& source_order,
	int quantity,
	car& result)
{
	car base;
	if (SameVehicleType(source.thiscartype, target)) {
		base = source;
	}
	else {
		base = car(target);
		for (const auto& stored : source.orderseq) {
			orderdata fragment = stored;
			const int stored_quantity = StoredQuantity(fragment);
			const double weight = StoredWeight(fragment, stored_quantity);
			if (stored_quantity <= 0 ||
				base.thiscapacity.loadleft + 1e-5 < weight) {
				return false;
			}
			++g_dynamic_skyline_checks;
			if (SkylineStrategy(base, fragment, stored_quantity) <
				stored_quantity) {
				return false;
			}
			fragment.tuo_last_packed = stored_quantity;
			fragment.weight_last_packed = static_cast<float>(weight);
			base.UpdateCapacity(fragment, false);
		}
	}

	orderdata appended = source_order;
	const double appended_weight =
		static_cast<double>(quantity) * source_order.weightpertuo;
	if (base.thiscapacity.loadleft + 1e-5 < appended_weight) return false;
	++g_dynamic_skyline_checks;
	if (SkylineStrategy(base, appended, quantity) < quantity) return false;
	appended.tuo_last_packed = quantity;
	appended.weight_last_packed = static_cast<float>(appended_weight);
	base.UpdateCapacity(appended, false);
	base.stop_times = source.stop_times;
	base.FullFlag = base.FullFlag || OrderCapReached(base.orderseq.size());
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
	base.pending_premerge_reservations =
		source.pending_premerge_reservations;
#endif
	result = std::move(base);
	return true;
}

bool TryGlobalPalletRepack(
	const vector<orderdata>& manifest,
	const cartype& target,
	car& repacked)
{
    ++g_dynamic_skyline_checks;
    ++g_joint_pallet_layout_attempts;
    return ComboRepack(manifest, target, repacked);
}

// Complete route-level repacking.  No geometry from source is reused: every
// append/retype/look-ahead test starts with an empty vehicle and is therefore
// deterministic for a fixed manifest.
bool JointRepackWithAppend(
	const car& source,
	const cartype& target,
	const orderdata& source_order,
	int quantity,
	car& result)
{
	++g_joint_route_calls;
	if (OrderCapReached(source.orderseq.size())) {
		++g_dynamic_order_limit_rejects;
		++g_joint_route_failures;
		return false;
	}
	vector<orderdata> manifest = source.orderseq;
	orderdata appended = source_order;
	appended.tuo_last_packed = quantity;
	appended.weight_last_packed = static_cast<float>(
		static_cast<double>(quantity) * source_order.weightpertuo);
	manifest.push_back(appended);

	double total_weight = 0.0;
	double total_area = 0.0;
	for (const auto& fragment : manifest) {
		const int stored_quantity = StoredQuantity(fragment);
		total_weight += StoredWeight(fragment, stored_quantity);
		total_area += StoredArea(fragment, stored_quantity);
		if (!PalletFitsVehicleInEitherOrientation(fragment, target)) {
			++g_dynamic_capacity_rejects;
			++g_joint_route_failures;
			return false;
		}
	}
	if (total_weight > target.maxload + 1e-5) {
		++g_dynamic_weight_rejects;
		++g_joint_route_failures;
		return false;
	}
	if (total_area > static_cast<double>(target.length) * target.width + 1e-5) {
		++g_dynamic_capacity_rejects;
		++g_joint_route_failures;
		return false;
	}

	bool feasible = false;
	if (false) {
		++g_joint_primary_calls;
		const auto primary_started = Clock::now();
		if (g_joint_pack_mode == 1 || g_joint_pack_mode == 3) {
			feasible = TryLegacyIncrementalAppend(
				source, target, source_order, quantity, result);
		}
		else {
			feasible = TryFrozenBlockRepack(
				manifest, target, result, true);
		}
		g_joint_primary_time_ns +=
			std::chrono::duration_cast<std::chrono::nanoseconds>(
				Clock::now() - primary_started).count();
		if (feasible) ++g_joint_primary_successes;
		else ++g_joint_primary_failures;
	}

	if (!feasible) {
		++g_joint_pallet_calls;
		const auto pallet_started = Clock::now();
		feasible = TryGlobalPalletRepack(manifest, target, result);
		g_joint_pallet_time_ns +=
			std::chrono::duration_cast<std::chrono::nanoseconds>(
				Clock::now() - pallet_started).count();
		if (feasible) ++g_joint_pallet_successes;
		else ++g_joint_pallet_failures;
	}
	if (!feasible) {
		++g_joint_route_failures;
		return false;
	}
	++g_joint_route_successes;
	result.stop_times = source.stop_times;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
	result.pending_premerge_reservations =
		source.pending_premerge_reservations;
#endif
	result.FullFlag = result.FullFlag || OrderCapReached(result.orderseq.size());
	return true;
}

int ActionRank(DynamicVehicleActionKind kind) {
	switch (kind) {
	case DynamicVehicleActionKind::Reuse: return 0;
	case DynamicVehicleActionKind::Retype: return 1;
	default: return 2;
	}
}

void ConsiderDynamicAction(
	DynamicVehicleActionKind kind,
	size_t route_index,
	double delta_cost,
	car&& resulting_route,
	DynamicVehicleAction& best)
{
	if (!std::isfinite(delta_cost)) return;
	++g_dynamic_candidates;
	const bool strictly_better = delta_cost + 1e-7 < best.delta_cost;
	const bool tied_but_preferred =
		std::abs(delta_cost - best.delta_cost) <= 1e-7 &&
		ActionRank(kind) < ActionRank(best.kind);
	if (!best.feasible || strictly_better || tied_but_preferred) {
		best.kind = kind;
		best.route_index = route_index;
		best.delta_cost = delta_cost;
		best.resulting_route = std::move(resulting_route);
		best.feasible = true;
	}
}

DynamicVehicleAction SelectDynamicVehicleActionUnpruned(
	const orderdata& order,
	int quantity,
	const vector<car>& CarSequence,
	const vector<cartype>& CarTypeVec,
	const vector<distancedata>& DistanceVec)
{
	DynamicVehicleAction best;

	if (order.carshareflag) {
		for (size_t route_index = 0;
			route_index < CarSequence.size();
			++route_index) {
			const car& route = CarSequence[route_index];
			if (OrderCapReached(route.orderseq.size())) {
				++g_dynamic_order_limit_rejects;
				continue;
			}

			const double old_cost = DynamicRouteCost(route, DistanceVec);
			bool any_aggregate_fit = false;
			for (const auto& target : CarTypeVec) {
				if (target.maxload + 1e-5 < route.thiscartype.maxload) continue;
				if (PassesAggregateCapacity(
					route, target, order, quantity)) {
					any_aggregate_fit = true;
					break;
				}
			}
			if (!any_aggregate_fit) {
				++g_dynamic_aggregate_route_rejects;
				continue;
			}

			for (const auto& target : CarTypeVec) {
				if (target.maxload + 1e-5 < route.thiscartype.maxload) continue;
				if (!PassesAggregateCapacity(
					route, target, order, quantity)) {
					++g_dynamic_capacity_rejects;
					continue;
				}

				const bool same_type = SameVehicleType(target, route.thiscartype);
				if (!g_dynamic_retype_enabled && !same_type) continue;
				car result;
				if (!JointRepackWithAppend(
					route, target, order, quantity, result)) continue;
				const double new_cost = DynamicRouteCost(result, DistanceVec);
				ConsiderDynamicAction(
					same_type
						? DynamicVehicleActionKind::Reuse
						: DynamicVehicleActionKind::Retype,
					route_index,
					new_cost - old_cost,
					std::move(result),
					best);
			}
		}
	}

	for (const auto& target : CarTypeVec) {
		car empty(target);
		if (!PassesAggregateCapacity(empty, target, order, quantity)) {
			++g_dynamic_capacity_rejects;
			continue;
		}
		car result;
		if (!JointRepackWithAppend(
			empty, target, order, quantity, result)) continue;
		ConsiderDynamicAction(
			DynamicVehicleActionKind::OpenNew,
			std::numeric_limits<size_t>::max(),
			DynamicRouteCost(result, DistanceVec),
			std::move(result),
			best);
	}

	return best;
}

vector<DynamicVehicleAction> EnumerateDynamicVehicleActionsPruned(
	const orderdata& order,
	int quantity,
	const vector<car>& CarSequence,
	const vector<cartype>& CarTypeVec,
	const vector<distancedata>& DistanceVec,
	size_t action_limit,
	const orderdata* lookahead_order = nullptr,
	int lookahead_quantity = 0)
{
	vector<DynamicVehicleAction> actions;
	if (action_limit == 0) return actions;
	vector<DynamicVehicleCandidate> candidates;
	size_t ordinal = 0;

	if (order.carshareflag) {
		for (size_t route_index = 0;
			route_index < CarSequence.size();
			++route_index) {
			const car& route = CarSequence[route_index];
			if (OrderCapReached(route.orderseq.size())) {
				++g_dynamic_order_limit_rejects;
				continue;
			}

			const double old_cost = DynamicRouteCost(route, DistanceVec);
			if (!std::isfinite(old_cost)) continue;
			const double route_weight = RouteStoredWeight(route);
			const double route_area = RouteStoredArea(route);

			// If no current-or-larger fleet type can satisfy the aggregate
			// weight and deck-area lower bounds, skip the route as a whole.
			bool any_aggregate_fit = false;
			for (const auto& target : CarTypeVec) {
				if (target.maxload + 1e-5 < route.thiscartype.maxload) continue;
				if (PassesAggregateCapacity(
					route_weight, route_area,
					route, target, order, quantity)) {
					any_aggregate_fit = true;
					break;
				}
			}
			if (!any_aggregate_fit) {
				++g_dynamic_aggregate_route_rejects;
				continue;
			}

			for (const auto& target : CarTypeVec) {
				// Keep the current type or upgrade. Final skyline downsizing
				// remains responsible for later downgrades.
				if (target.maxload + 1e-5 < route.thiscartype.maxload) continue;
				if (!PassesAggregateCapacity(
					route_weight, route_area,
					route, target, order, quantity)) {
					++g_dynamic_capacity_rejects;
					continue;
				}
				const bool same_type = SameVehicleType(target, route.thiscartype);
				if (!g_dynamic_retype_enabled && !same_type) continue;
				const car cost_only =
					MakeCostOnlyRoute(route, target, order, quantity);
				const double delta_cost =
					DynamicRouteCost(cost_only, DistanceVec) - old_cost;
				if (!std::isfinite(delta_cost)) continue;
				candidates.push_back({
					same_type
						? DynamicVehicleActionKind::Reuse
						: DynamicVehicleActionKind::Retype,
					route_index,
					target,
					delta_cost,
					ordinal++
				});
			}
		}
	}

	for (const auto& target : CarTypeVec) {
		car empty(target);
		if (!PassesAggregateCapacity(empty, target, order, quantity)) {
			++g_dynamic_capacity_rejects;
			continue;
		}
		const car cost_only =
			MakeCostOnlyRoute(empty, target, order, quantity);
		const double delta_cost =
			DynamicRouteCost(cost_only, DistanceVec);
		if (!std::isfinite(delta_cost)) continue;
		candidates.push_back({
			DynamicVehicleActionKind::OpenNew,
			std::numeric_limits<size_t>::max(),
			target,
			delta_cost,
			ordinal++
		});
	}

	// Transportation delta does not depend on the geometric packing layout.
	// Rank all actions first, then invoke Skyline only until the cheapest
	// feasible action (plus numerical ties) has been resolved.
	std::stable_sort(
		candidates.begin(),
		candidates.end(),
		[](const DynamicVehicleCandidate& left,
			const DynamicVehicleCandidate& right) {
			if (left.delta_cost != right.delta_cost) {
				return left.delta_cost < right.delta_cost;
			}
			const int left_rank = ActionRank(left.kind);
			const int right_rank = ActionRank(right.kind);
			if (left_rank != right_rank) return left_rank < right_rank;
			return left.ordinal < right.ordinal;
		});

	// The old pre-merge heuristic is used only as a proposal generator here.
	// It does not reserve or consume a future order. Find the current action
	// whose vehicle/route gives the cheapest joint route after also inserting
	// the next distinct order. This may deliberately propose a larger vehicle
	// that is not among the cheapest one-step actions.
	size_t proposal_index = candidates.size();
	double proposal_joint_delta = std::numeric_limits<double>::infinity();
	if (lookahead_order != nullptr &&
		lookahead_quantity > 0 &&
		order.carshareflag &&
		lookahead_order->carshareflag &&
		order.ordernum != lookahead_order->ordernum) {
		for (size_t i = 0; i < candidates.size(); ++i) {
			const auto& candidate = candidates[i];
			car current_cost_only;
			double old_cost = 0.0;
			if (candidate.kind == DynamicVehicleActionKind::OpenNew) {
				current_cost_only = MakeCostOnlyRoute(
					car(candidate.target_type),
					candidate.target_type,
					order,
					quantity);
			}
			else {
				const car& route = CarSequence[candidate.route_index];
				old_cost = DynamicRouteCost(route, DistanceVec);
				current_cost_only = MakeCostOnlyRoute(
					route,
					candidate.target_type,
					order,
					quantity);
			}
			if (OrderCapReached(current_cost_only.orderseq.size()) ||
				!PassesAggregateCapacity(
					current_cost_only,
					candidate.target_type,
					*lookahead_order,
					lookahead_quantity)) {
				continue;
			}
			const car joint_cost_only = MakeCostOnlyRoute(
				current_cost_only,
				candidate.target_type,
				*lookahead_order,
				lookahead_quantity);
			const double joint_delta =
				DynamicRouteCost(joint_cost_only, DistanceVec) - old_cost;
			if (joint_delta < proposal_joint_delta) {
				proposal_joint_delta = joint_delta;
				proposal_index = i;
			}
		}
	}

	auto materialize_candidate =
		[&](const DynamicVehicleCandidate& candidate,
			bool lookahead_proposal,
			bool validate_future,
			DynamicVehicleAction& action) {
			car base(candidate.target_type);
			if (candidate.kind == DynamicVehicleActionKind::OpenNew) {
				// Keep the empty base created above.
			}
			else {
				base = CarSequence[candidate.route_index];
			}

			car result;
			if (!JointRepackWithAppend(
				base,
				candidate.target_type,
				order,
				quantity,
				result)) return false;
			if (validate_future) {
				car future_result;
				if (lookahead_order == nullptr ||
					!JointRepackWithAppend(
						result,
						candidate.target_type,
						*lookahead_order,
						lookahead_quantity,
						future_result)) {
					return false;
				}
			}
			action.kind = candidate.kind;
			action.route_index = candidate.route_index;
			action.delta_cost = candidate.delta_cost;
			action.resulting_route = std::move(result);
			action.feasible = true;
			action.lookahead_proposal = lookahead_proposal;
			++g_dynamic_candidates;
			return true;
		};

	for (size_t candidate_index = 0;
		candidate_index < candidates.size();
		++candidate_index) {
		const auto& candidate = candidates[candidate_index];
		if (actions.size() >= action_limit) {
			g_dynamic_cost_prunes += static_cast<int>(
				candidates.size() - candidate_index);
			break;
		}

		DynamicVehicleAction action;
		if (materialize_candidate(
			candidate, false, false, action)) {
			actions.push_back(std::move(action));
		}
	}

	if (proposal_index < candidates.size()) {
		const auto& proposal = candidates[proposal_index];
		const bool already_selected = std::any_of(
			actions.begin(),
			actions.end(),
			[&](const DynamicVehicleAction& action) {
				return action.kind == proposal.kind &&
					action.route_index == proposal.route_index &&
					SameVehicleType(
						action.resulting_route.thiscartype,
						proposal.target_type);
			});
		if (!already_selected) {
			DynamicVehicleAction action;
			if (materialize_candidate(
				proposal, true, true, action)) {
				actions.push_back(std::move(action));
				++g_dynamic_proposals_generated;
			}
		}
	}

	return actions;
}

DynamicVehicleAction SelectDynamicVehicleActionPruned(
	const orderdata& order,
	int quantity,
	const vector<car>& CarSequence,
	const vector<cartype>& CarTypeVec,
	const vector<distancedata>& DistanceVec)
{
	vector<DynamicVehicleAction> actions =
		EnumerateDynamicVehicleActionsPruned(
			order,
			quantity,
			CarSequence,
			CarTypeVec,
			DistanceVec,
			1);
	return actions.empty() ? DynamicVehicleAction() : std::move(actions.front());
}

DynamicVehicleAction SelectDynamicVehicleAction(
	const orderdata& order,
	int quantity,
	const vector<car>& CarSequence,
	const vector<cartype>& CarTypeVec,
	const vector<distancedata>& DistanceVec)
{
	if (g_dynamic_cost_pruning_enabled == 0) {
		return SelectDynamicVehicleActionUnpruned(
			order, quantity, CarSequence, CarTypeVec, DistanceVec);
	}
	return SelectDynamicVehicleActionPruned(
		order, quantity, CarSequence, CarTypeVec, DistanceVec);
}

int DynamicFragmentQuantity(
	const orderdata& order,
	const vector<cartype>& CarTypeVec)
{
	if (!order.devisionflag) return order.tuoleft;
	if (CarTypeVec.empty()) return 0;

	orderdata copy = order;
	car largest(CarTypeVec.front());
	int packed = SkylineStrategy(largest, copy, order.tuoleft);
	if (order.weightpertuo > 0.0f) {
		packed = std::min(
			packed,
			static_cast<int>(std::floor(
				CarTypeVec.front().maxload / order.weightpertuo)));
	}

	// Skyline geometry, vehicle capacity, and order coverage are all measured
	// in integer pallets. Business set counts do not constrain physical pallet
	// splitting and must not be used to round a feasible fragment down.
	return std::min(packed, order.tuoleft);
}

struct DynamicBeamFragment {
	orderdata order;
	int quantity = 0;
};

struct DynamicBeamState {
	vector<car> routes;
	double accumulated_cost = 0.0;
	double ranking_cost = 0.0;
	int reuse_actions = 0;
	int retype_actions = 0;
	int open_actions = 0;
	int proposal_actions = 0;
	size_t ordinal = 0;
	bool greedy_lineage = true;
};

void ApplyAdditionalGlobalPalletDownsize(
	vector<car>& routes,
	const vector<cartype>& vehicle_types)
{
#ifdef FINAL_SKYLINE_DOWNSIZE
	g_last_downgraded_routes = 0;
	g_last_downsize_weight_rejects = 0;
	g_last_downsize_area_rejects = 0;
	g_last_downsize_skyline_checks = 0;
	for (auto& route : routes) {
		double total_weight = 0.0;
		double total_area = 0.0;
		for (const auto& fragment : route.orderseq) {
			const int quantity = StoredQuantity(fragment);
			total_weight += StoredWeight(fragment, quantity);
			total_area += StoredArea(fragment, quantity);
		}
		for (auto type_iter = vehicle_types.rbegin();
			type_iter != vehicle_types.rend(); ++type_iter) {
			// Vehicle types are largest to smallest; test only strict downsizes.
			if (type_iter->maxload + EPS >= route.thiscartype.maxload) continue;
			if (total_weight > type_iter->maxload + EPS) {
				++g_last_downsize_weight_rejects;
				continue;
			}
			if (total_area >
				static_cast<double>(type_iter->length) * type_iter->width + EPS) {
				++g_last_downsize_area_rejects;
				continue;
			}
			++g_last_downsize_skyline_checks;
			car repacked;
			if (!TryGlobalPalletRepack(route.orderseq, *type_iter, repacked)) {
				continue;
			}
			repacked.stop_times = route.stop_times;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
			repacked.pending_premerge_reservations =
				route.pending_premerge_reservations;
#endif
			route = std::move(repacked);
			++g_last_downgraded_routes;
			break;
		}
	}
#else
	AdjustCarSequence(routes, vehicle_types);
#endif
}

void AdjustRoutesWithGlobalPalletSkyline(
	vector<car>& routes,
	const vector<cartype>& vehicle_types)
{
	// Compatibility baseline: the before_pod_key decoder finalized vehicle
	// types through AdjustCarSequence. Dynamic full-pallet packing, its cache,
	// and its safe prefilters remain active during decoding; the additional
	// global-pallet downsize pass above is retained for separate experiments.
	AdjustCarSequence(routes, vehicle_types);
	g_last_downgraded_routes = 0;
	g_last_downsize_weight_rejects = 0;
	g_last_downsize_area_rejects = 0;
	g_last_downsize_skyline_checks = 0;
}

double FinalizeRoutesAndCalculateCost(
	vector<car>& routes,
	const vector<cartype>& vehicle_types,
	const vector<distancedata>& distances)
{
	AdjustRoutesWithGlobalPalletSkyline(routes, vehicle_types);
	double total_cost = 0.0;
	for (auto& route : routes) {
		vector<orderdata> unvisited = route.orderseq;
		string current_position =
			unvisited.empty() ? string() : unvisited.front().start;
		unordered_set<string> charged_orders;
		route.order_cost.clear();
		while (!unvisited.empty()) {
			double best_distance = 1e9;
			size_t best_index = unvisited.size();
			for (size_t i = 0; i < unvisited.size(); ++i) {
				const double distance =
					GetDistance(current_position, unvisited[i].end, distances);
				if (distance < best_distance) {
					best_distance = distance;
					best_index = i;
				}
			}
			if (best_index == unvisited.size()) {
				throw std::runtime_error(
					"missing distance while rebuilding final route cost: " +
					current_position + " -> " + unvisited.front().end);
			}
			const bool new_original_order =
				charged_orders.insert(unvisited[best_index].ordernum).second;
			const double merge_fee =
				new_original_order && charged_orders.size() > 1 ? 500.0 : 0.0;
			route.order_cost.push_back(
				best_distance * route.thiscartype.cost + merge_fee);
			current_position = unvisited[best_index].end;
			unvisited.erase(unvisited.begin() + best_index);
		}
		total_cost +=
			accumulate(route.order_cost.begin(), route.order_cost.end(), 0.0);
	}
	return total_cost;
}

void RecordBeamAction(
	DynamicBeamState& state,
	DynamicVehicleActionKind kind,
	bool lookahead_proposal)
{
	if (lookahead_proposal) ++state.proposal_actions;
	switch (kind) {
	case DynamicVehicleActionKind::Reuse:
		++state.reuse_actions;
		break;
	case DynamicVehicleActionKind::Retype:
		++state.retype_actions;
		break;
	case DynamicVehicleActionKind::OpenNew:
		++state.open_actions;
		break;
	}
}

bool BuildDynamicBeamFragments(
	const vector<orderdata>& sorted_orders,
	const vector<cartype>& vehicle_types,
	vector<DynamicBeamFragment>& fragments)
{
	fragments.clear();
	for (const auto& source : sorted_orders) {
		orderdata remaining = source;
		while (remaining.tuoleft > 0) {
			const int quantity =
				DynamicFragmentQuantity(remaining, vehicle_types);
			if (quantity <= 0) return false;
			DynamicBeamFragment fragment;
			fragment.order = remaining;
			fragment.quantity = quantity;
			fragments.push_back(std::move(fragment));
			remaining.tuoleft -= quantity;
			remaining.weightleft = static_cast<int>(
				std::max(
					0.0f,
					remaining.tuoleft * remaining.weightpertuo));
		}
	}
	return true;
}

bool RunDynamicVehicleBeam(
	const vector<orderdata>& sorted_orders,
	const vector<cartype>& vehicle_types,
	const vector<distancedata>& distances,
	vector<car>& selected_routes,
	double& selected_cost)
{
	vector<DynamicBeamFragment> fragments;
	if (!BuildDynamicBeamFragments(
		sorted_orders, vehicle_types, fragments)) {
		return false;
	}

	const size_t beam_width = static_cast<size_t>(
		std::max(1, g_dynamic_beam_width));
	const size_t actions_per_state = static_cast<size_t>(
		std::max(1, g_dynamic_beam_actions_per_state));
	vector<DynamicBeamState> beam(1);
	size_t next_ordinal = 1;
	g_dynamic_beam_peak_states = 1;

	for (size_t fragment_index = 0;
		fragment_index < fragments.size();
		++fragment_index) {
		const auto& fragment = fragments[fragment_index];
		const DynamicBeamFragment* proposal_lookahead = nullptr;
		if (beam_width > 1) {
			for (size_t future_index = fragment_index + 1;
				future_index < fragments.size();
				++future_index) {
				if (fragments[future_index].order.ordernum !=
					fragment.order.ordernum) {
					proposal_lookahead = &fragments[future_index];
					break;
				}
			}
		}
		vector<DynamicBeamState> next_beam;
		next_beam.reserve(beam.size() * (actions_per_state + 1));
		g_dynamic_beam_states_expanded += static_cast<int>(beam.size());

		for (const auto& state : beam) {
			vector<DynamicVehicleAction> actions =
				EnumerateDynamicVehicleActionsPruned(
					fragment.order,
					fragment.quantity,
					state.routes,
					vehicle_types,
					distances,
					actions_per_state,
					proposal_lookahead == nullptr
						? nullptr
						: &proposal_lookahead->order,
					proposal_lookahead == nullptr
						? 0
						: proposal_lookahead->quantity);
			for (size_t action_index = 0;
				action_index < actions.size();
				++action_index) {
				auto& action = actions[action_index];
				DynamicBeamState child = state;
				child.accumulated_cost += action.delta_cost;
				child.ranking_cost = child.accumulated_cost;
				child.ordinal = next_ordinal++;
				child.greedy_lineage =
					state.greedy_lineage && action_index == 0;
				RecordBeamAction(
					child, action.kind, action.lookahead_proposal);
				if (action.kind == DynamicVehicleActionKind::OpenNew) {
					child.routes.push_back(
						std::move(action.resulting_route));
				}
				else {
					child.routes[action.route_index] =
						std::move(action.resulting_route);
				}
				// One-step rollout supplies the Beam ranking with the real
				// consequence of the current vehicle choice. It is only a
				// ranking estimate; the future fragment is not consumed.
				if (beam_width > 1 &&
					fragment_index + 1 < fragments.size()) {
					const auto& next_fragment =
						fragments[fragment_index + 1];
					vector<DynamicVehicleAction> rollout =
						EnumerateDynamicVehicleActionsPruned(
							next_fragment.order,
							next_fragment.quantity,
							child.routes,
							vehicle_types,
							distances,
							1);
					if (!rollout.empty()) {
						child.ranking_cost += rollout.front().delta_cost;
					}
				}
				next_beam.push_back(std::move(child));
			}
		}

		if (next_beam.empty()) return false;
		std::stable_sort(
			next_beam.begin(),
			next_beam.end(),
			[](const DynamicBeamState& left,
				const DynamicBeamState& right) {
				if (left.ranking_cost != right.ranking_cost) {
					return left.ranking_cost < right.ranking_cost;
				}
				if (left.accumulated_cost != right.accumulated_cost) {
					return left.accumulated_cost <
						right.accumulated_cost;
				}
				if (left.routes.size() != right.routes.size()) {
					return left.routes.size() < right.routes.size();
				}
				return left.ordinal < right.ordinal;
			});
		if (next_beam.size() > beam_width) {
			// Multi-queue Beam selection: half of the slots protect states
			// that are best under exact cost accumulated so far, while the
			// other half pursue the one-step/pre-merge lookahead objective.
			// This prevents the exploratory objective from erasing the useful
			// myopic branch.
			vector<DynamicBeamState> cost_order = next_beam;
			std::stable_sort(
				cost_order.begin(),
				cost_order.end(),
				[](const DynamicBeamState& left,
					const DynamicBeamState& right) {
					if (left.accumulated_cost !=
						right.accumulated_cost) {
						return left.accumulated_cost <
							right.accumulated_cost;
					}
					if (left.routes.size() != right.routes.size()) {
						return left.routes.size() < right.routes.size();
					}
					return left.ordinal < right.ordinal;
				});
			vector<DynamicBeamState> selected;
			selected.reserve(beam_width);
			const size_t cost_quota = (beam_width + 1) / 2;
			for (const auto& state : cost_order) {
				if (selected.size() >= cost_quota) break;
				selected.push_back(state);
			}
			for (const auto& state : next_beam) {
				if (selected.size() >= beam_width) break;
				const bool duplicate = std::any_of(
					selected.begin(),
					selected.end(),
					[&](const DynamicBeamState& chosen) {
						return chosen.ordinal == state.ordinal;
					});
				if (!duplicate) selected.push_back(state);
			}
			auto greedy_iter = std::find_if(
				next_beam.begin(),
				next_beam.end(),
				[](const DynamicBeamState& state) {
					return state.greedy_lineage;
				});
			if (greedy_iter != next_beam.end()) {
				const bool greedy_selected = std::any_of(
					selected.begin(),
					selected.end(),
					[](const DynamicBeamState& state) {
						return state.greedy_lineage;
					});
				if (!greedy_selected) {
					selected.back() = *greedy_iter;
				}
			}
			std::stable_sort(
				selected.begin(),
				selected.end(),
				[](const DynamicBeamState& left,
					const DynamicBeamState& right) {
					if (left.ranking_cost != right.ranking_cost) {
						return left.ranking_cost < right.ranking_cost;
					}
					if (left.accumulated_cost != right.accumulated_cost) {
						return left.accumulated_cost <
							right.accumulated_cost;
					}
					return left.ordinal < right.ordinal;
				});
			next_beam = std::move(selected);
		}
		g_dynamic_beam_peak_states = std::max(
			g_dynamic_beam_peak_states,
			static_cast<int>(next_beam.size()));
		beam = std::move(next_beam);
	}

	if (beam.empty()) return false;
	size_t selected_index = 0;
	double best_final_cost = std::numeric_limits<double>::infinity();
	for (size_t i = 0; i < beam.size(); ++i) {
		vector<car> finalized_routes = beam[i].routes;
		const double final_cost = FinalizeRoutesAndCalculateCost(
			finalized_routes, vehicle_types, distances);
		if (final_cost < best_final_cost ||
			(final_cost == best_final_cost &&
				beam[i].accumulated_cost <
					beam[selected_index].accumulated_cost)) {
			best_final_cost = final_cost;
			selected_index = i;
		}
	}
	selected_routes = std::move(beam[selected_index].routes);
	selected_cost = best_final_cost;
	g_dynamic_reuse_actions = beam[selected_index].reuse_actions;
	g_dynamic_retype_actions = beam[selected_index].retype_actions;
	g_dynamic_open_actions = beam[selected_index].open_actions;
	g_dynamic_proposal_actions = beam[selected_index].proposal_actions;
	return true;
}

void RecordSelectedAction(DynamicVehicleActionKind kind) {
	switch (kind) {
	case DynamicVehicleActionKind::Reuse:
		++g_dynamic_reuse_actions;
		break;
	case DynamicVehicleActionKind::Retype:
		++g_dynamic_retype_actions;
		break;
	case DynamicVehicleActionKind::OpenNew:
		++g_dynamic_open_actions;
		break;
	}
}

} // namespace

//double PocEval(int* var, int nn, vector<car>& CarSequence, vector<distancedata>& DistanceVec, vector<orderdata> ShareOrderVec, const vector<cartype>& CarTypeVec, map<string, car>& mapOrdernumToCar)
//{
//	double total_cost = 0;
//	car firstcar, secondcar;
//	vector<car> AvailableCarSeq;
//	string this_order;
//	CarSequence.clear();
//	mapOrdernumToCar.erase(mapOrdernumToCar.begin(), mapOrdernumToCar.end());
//	//锟饺硷拷锟斤拷每锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟斤拷
//	for (int i = 0; i < nn; i++)
//	{
//		ShareOrderVec[i].priority = var[i];
//	}
//	sort(ShareOrderVec.begin(), ShareOrderVec.end(), comp);
//
//	for (vector<orderdata>::iterator iter = ShareOrderVec.begin(); iter != ShareOrderVec.end(); iter++)
//	{
//		if (iter->devisionflag) //锟斤拷锟斤拷要锟斤拷装锟斤拷锟斤拷选锟秸筹拷,锟斤拷拼锟斤拷锟斤拷选锟铰筹拷
//		{
//			firstcar = iter->SelectEmptyCar(CarTypeVec, CarSequence);
//			for (auto dis_iter = DistanceVec.begin(); dis_iter != DistanceVec.end(); dis_iter++)
//			{
//				if (dis_iter->start == iter->start & dis_iter->end == iter->end)
//				{
//					total_cost += dis_iter->distance * firstcar.thiscartype.cost;
//				}
//			}
//			//锟叫讹拷锟杰诧拷锟斤拷枚锟斤拷锟斤拷某锟斤拷锟?
//			AvailableCarSeq = iter->SelectOneUsedCar(CarSequence);
//			secondcar = iter->SelectEmptyCar(CarTypeVec, CarSequence);
//			this_order = iter->ordernum;
//			mapOrdernumToCar.insert(pair<string, car>(this_order, secondcar));
//			AvailableCarSeq.push_back(secondcar);
//			//锟斤拷锟斤拷AvailableCarSeq选锟斤拷锟斤拷前锟缴憋拷锟斤拷偷某锟?
//			secondcar = iter->FindMinCost(DistanceVec, AvailableCarSeq,  total_cost);
//			iter->tuo_last_packed = iter->tuoleft;
//			iter->weight_last_packed = iter->weightleft;
//			iter->weightleft = 0;
//			iter->tuoleft = 0;
//			secondcar.UpdateCapacity(*iter);
//			if (CarSequence.end() == find(CarSequence.begin(), CarSequence.end(), secondcar))  //没锟揭碉拷
//			{
//				CarSequence.push_back(secondcar);
//			}
//			else
//			{
//				auto iter_car = find(CarSequence.begin(), CarSequence.end(), secondcar);
//				iter_car->UpdateCapacity(*iter);
//			}
//		}
//		else if (!iter->devisionflag)  //锟斤拷锟斤拷要锟街筹拷锟斤拷锟斤拷冉峡锟斤拷鲁锟斤拷筒锟斤拷锟剿拷拇锟斤拷鄹锟叫★拷锟斤拷锟轿拷锟斤拷锟斤拷锟斤拷锟斤拷懿锟斤拷锟斤拷锟斤拷锟斤拷只锟斤拷锟斤拷锟斤拷锟斤拷全锟斤拷锟斤拷锟斤拷锟斤拷
//		{
//			AvailableCarSeq = iter->SelectOneUsedCar(CarSequence);
//			firstcar = iter->SelectEmptyCar(CarTypeVec, CarSequence);
//			this_order = iter->ordernum;
//			mapOrdernumToCar.insert(pair<string, car>(this_order, firstcar));
//			AvailableCarSeq.push_back(firstcar);
//			//锟斤拷锟斤拷AvailableCarSeq选锟斤拷锟斤拷前锟缴憋拷锟斤拷偷某锟?
//			firstcar = iter->FindMinCost(DistanceVec, AvailableCarSeq,  total_cost);
//			iter->tuo_last_packed = iter->tuoleft;
//			iter->weight_last_packed = iter->weightleft;
//			iter->weightleft = 0;
//			iter->tuoleft = 0;
//			firstcar.UpdateCapacity(*iter);
//			if (CarSequence.end() == find(CarSequence.begin(), CarSequence.end(), firstcar))
//			{
//				CarSequence.push_back(firstcar);
//			}
//			else
//			{
//				auto iter_car = find(CarSequence.begin(), CarSequence.end(), firstcar);
//				iter_car->UpdateCapacity(*iter);
//			}
//		}
//		else
//			std::cout << "-------------锟斤拷锟斤拷锟斤拷" << iter->ordernum << "devisionflag未锟斤拷锟斤拷-----------------";
//
//	}
//	return total_cost;
//}
// ===================== 锟斤拷锟斤拷锟斤拷未锟斤拷啥锟斤拷锟斤拷锟斤拷锟?+ 同目锟侥碉拷统锟斤拷 =====================
// 全锟斤拷未锟斤拷啥锟斤拷锟斤拷锟斤拷椋猴拷娲拷锟斤拷锟轿达拷锟斤拷锟斤拷亩锟斤拷锟斤拷锟斤拷锟斤拷锟揭伙拷锟斤拷锟斤拷瞥锟揭伙拷锟?

/**
 * @brief 锟斤拷始锟斤拷未锟斤拷啥锟斤拷锟斤拷锟斤拷椋拷锟斤拷锟絇ocEval锟斤拷始时锟斤拷锟斤拷1锟轿ｏ拷
 * @param all_orders 锟斤拷锟叫达拷锟斤拷锟斤拷锟斤拷拼锟斤拷锟斤拷锟斤拷锟叫憋拷锟斤拷ShareOrderVec锟斤拷
 */
void InitUnfinishedOrders(const std::vector<orderdata>& all_orders) {
	g_unfinishedOrders.clear();
	g_unfinishedOrders = all_orders;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
	g_premergeReservedOrders.clear();
#endif
}

/**
 * @brief 锟狡筹拷锟窖达拷锟斤拷锟侥讹拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷茫锟?
 * @param processed_order 锟斤拷锟斤拷纱锟斤拷锟斤拷亩锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟狡ワ拷洌?
 */
void RemoveProcessedOrder(const orderdata& processed_order) {
	for (auto iter = g_unfinishedOrders.begin(); iter != g_unfinishedOrders.end(); ++iter) {
		if (iter->ordernum == processed_order.ordernum) { // 锟斤拷锟斤拷锟斤拷锟斤拷唯一匹锟斤拷
			g_unfinishedOrders.erase(iter);
			break;
		}
	}
}

/**
 * @brief 统锟斤拷未锟斤拷啥锟斤拷锟斤拷锟斤拷氲鼻帮拷锟斤拷锟侥匡拷牡锟斤拷锟酵拷锟斤拷锟斤拷锟斤拷锟斤拷懦锟斤拷锟斤拷锟斤拷锟?
 * @param target_order 锟斤拷前锟斤拷锟斤拷锟侥讹拷锟斤拷锟斤拷锟斤拷统锟斤拷锟斤拷同目锟侥地讹拷锟斤拷锟斤拷
 * @return 同目锟侥地碉拷未锟斤拷啥锟斤拷锟斤拷锟斤拷锟?
 */
double GetDistance(const string& start, const string& end, const vector<distancedata>& DistanceVec) {
	if (start == end) return 0.0;
	for (const auto& dis : DistanceVec) {
		if ((dis.start == start && dis.end == end) || (dis.start == end && dis.end == start)) {
			return dis.distance;
		}
	}
	return 1e9; // 未锟揭碉拷锟斤拷锟截硷拷锟斤拷值
}
// 锟斤拷锟姐车锟斤拷锟斤拷前order_cost锟斤拷锟杰和ｏ拷锟斤拷锟矫筹拷锟斤拷锟斤拷锟斤拷锟斤拷杀锟斤拷锟?
double CalcCarTotalCost(const car& c) {
	return accumulate(c.order_cost.begin(), c.order_cost.end(), 0.0);
}
// 锟斤拷锟诫：锟斤拷锟斤拷锟斤拷恪⒃拷锟斤拷锟斤拷锟斤拷小锟斤拷锟斤拷锟斤拷锟斤拷荨锟斤拷锟轿伙拷杀锟?
// 锟斤拷锟斤拷锟斤拷锟教拷锟斤拷锟斤拷锟斤拷锟斤拷锟侥讹拷锟斤拷锟斤拷锟斤拷 + 锟斤拷路锟斤拷锟斤拷锟杰成憋拷
// 锟斤拷锟戒：锟斤拷锟斤拷始锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟饺拷锟斤拷锟斤拷拢锟斤拷亩锟教拷锟斤拷锟斤拷锟斤拷锟斤拷
// 锟斤拷锟侥ｏ拷锟斤拷锟斤拷锟斤拷前位锟斤拷 锟斤拷 锟斤拷锟斤拷锟秸点」锟侥撅拷锟斤拷选锟斤拷锟斤拷锟斤拷锟斤拷嵌锟斤拷锟斤拷锟斤拷
pair<vector<orderdata>, double> DynamicNearestNeighborSort_Ningde(
	const string& car_start, // 锟教讹拷为锟斤拷锟斤拷
	const vector<orderdata>& origin_orders,
	const vector<distancedata>& DistanceVec,
	double unit_cost) {

	vector<orderdata> unvisited_orders = origin_orders;
	vector<orderdata> sorted_orders;
	double new_total_cost = 0.0;
	string current_pos = car_start;

	//cout << "锟斤拷锟斤拷锟斤拷始锟斤拷锟斤拷锟斤拷态锟斤拷锟斤拷锟斤拷锟斤拷锟绞硷拷锟斤拷锟绞嘉伙拷茫锟? << current_pos << endl;

	while (!unvisited_orders.empty()) {
		double min_dist = 1e9;
		int min_index = -1;

		// 锟斤拷锟斤拷锟睫改ｏ拷锟斤拷锟斤拷未锟斤拷锟绞讹拷锟斤拷锟斤拷选锟斤拷锟斤拷前位锟斤拷 锟斤拷 锟斤拷锟斤拷锟秸点」锟斤拷锟斤拷锟?
		for (int i = 0; i < unvisited_orders.size(); i++) {
			// 锟斤拷锟斤拷锟斤拷锟饺拷锟斤拷锟斤拷拢锟斤拷锟斤拷锟斤拷锟姐到锟斤拷锟侥撅拷锟诫，直锟斤拷锟姐到锟秸碉拷木锟斤拷锟?
			double dist = GetDistance(current_pos, unvisited_orders[i].end, DistanceVec);
			if (dist < min_dist) {
				min_dist = dist;
				min_index = i;
			}
		}

		if (min_index != -1) {
			orderdata nearest_order = unvisited_orders[min_index];
			sorted_orders.push_back(nearest_order);

			// 锟缴憋拷锟斤拷锟姐：锟斤拷锟铰★拷锟矫讹拷锟斤拷锟秸点（锟斤拷为锟斤拷锟饺拷锟斤拷锟斤拷拢锟?
			// 锟斤拷要锟较革拷路锟斤拷锟斤拷锟斤拷前位锟矫★拷锟斤拷锟铰★拷锟斤拷锟斤拷锟秸点，也锟斤拷锟斤拷锟斤拷么锟姐，锟斤拷锟斤拷远锟窖∫?
			// 锟斤拷锟斤拷A锟斤拷锟斤拷锟斤拷实锟斤拷路锟斤拷锟斤拷锟斤拷前位锟矫★拷锟斤拷锟铰★拷锟斤拷锟斤拷锟秸点）锟斤拷锟狡硷拷
			double dist_current_to_ningde = GetDistance(current_pos, car_start, DistanceVec);
			double dist_ningde_to_end = GetDistance(car_start, nearest_order.end, DistanceVec);
			double single_cost = (dist_current_to_ningde + dist_ningde_to_end) * unit_cost;

			// 锟斤拷锟斤拷B锟斤拷锟津化ｏ拷锟斤拷前位锟矫★拷锟斤拷锟斤拷锟秸点，锟绞猴拷直锟斤不锟桔凤拷锟斤拷
			// double single_cost = min_dist * unit_cost;

			new_total_cost += single_cost;
			//cout << "选锟今订碉拷锟斤拷" << nearest_order.ordernum
				//<< "锟斤拷锟斤拷前位锟矫★拷锟斤拷锟斤拷锟秸碉拷锟斤拷耄? << min_dist
				//<< "锟斤拷锟斤拷锟斤拷锟斤拷锟缴憋拷锟斤拷" << single_cost << endl;

			// 锟斤拷锟铰碉拷前位锟斤拷为锟矫讹拷锟斤拷锟秸点（锟斤拷锟侥ｏ拷
			current_pos = nearest_order.end;
			//cout << "锟斤拷锟铰碉拷前位锟斤拷为锟斤拷锟斤拷锟秸点：" << current_pos << endl;

			unvisited_orders.erase(unvisited_orders.begin() + min_index);
		}
		else {
			break;
		}
	}

	return { sorted_orders, new_total_cost };
}

double CalcOriginOrderCost(
	const string& car_start, // 锟教讹拷锟斤拷锟斤拷
	const vector<orderdata>& origin_orders,
	const vector<distancedata>& DistanceVec,
	double unit_cost) {
	double origin_total_cost = 0.0;
	string current_pos = car_start;

	for (const auto& order : origin_orders) {
		// 锟斤拷锟铰成憋拷锟斤拷锟斤拷锟竭硷拷一锟铰ｏ拷锟斤拷前位锟矫★拷锟斤拷锟铰★拷锟斤拷锟斤拷锟秸碉拷
		double dist_current_to_ningde = GetDistance(current_pos, car_start, DistanceVec);
		double dist_ningde_to_end = GetDistance(car_start, order.end, DistanceVec);
		origin_total_cost += (dist_current_to_ningde + dist_ningde_to_end) * unit_cost;

		current_pos = order.end; // 同锟斤拷锟斤拷锟铰碉拷前位锟矫ｏ拷锟斤拷锟铰成憋拷锟竭硷拷一锟斤拷
	}

	return origin_total_cost;
}

//// ===================== 锟斤拷锟斤拷锟斤拷锟斤拷 =====================
#ifdef FINAL_SKYLINE_DOWNSIZE
static int RepairMissingOrderCoverage(
    vector<car>& routes,
    const vector<orderdata>& original_orders,
    const vector<cartype>& vehicle_types,
    const vector<distancedata>& distances)
{
    map<string, int> routed_quantity;
    for (const auto& route : routes) {
        for (const auto& order : route.orderseq) {
            if (order.tuo_last_packed > 0) {
                routed_quantity[order.ordernum] += order.tuo_last_packed;
            }
        }
    }

    int repaired_orders = 0;
    for (const auto& original : original_orders) {
        const int missing = original.tuonum - routed_quantity[original.ordernum];
        if (missing <= 0) continue;

        bool repaired = false;
        for (auto type_iter = vehicle_types.rbegin(); type_iter != vehicle_types.rend(); ++type_iter) {
            const double missing_weight = missing * original.weightpertuo;
            const double missing_area = missing * original.package_length * original.package_width;
            if (missing_weight > type_iter->maxload + EPS) continue;
            if (missing_area > type_iter->length * type_iter->width + EPS) continue;

            car replacement(*type_iter);
            orderdata fragment = original;
            fragment.tuoleft = missing;
            fragment.weightleft = static_cast<float>(missing_weight);
            const int packed = SkylineStrategy(replacement, fragment, missing);
            if (packed < missing) continue;

            fragment.tuo_last_packed = missing;
            fragment.weight_last_packed = static_cast<float>(missing_weight);
            fragment.tuoleft = 0;
            fragment.weightleft = 0;
            replacement.UpdateCapacity(fragment, false);
            const double direct_distance = GetDistance(distances, fragment.start, fragment.end);
            replacement.order_cost.push_back(direct_distance * type_iter->cost);
            routes.push_back(replacement);
            repaired = true;
            ++repaired_orders;
            break;
        }
        if (!repaired) {
            throw std::runtime_error("missing order cannot be repaired: " + original.ordernum);
        }
    }
    return repaired_orders;
}
#endif
double PocEval(int* var, int nn, vector<car>& CarSequence, vector<distancedata>& DistanceVec, vector<orderdata> ShareOrderVec, const vector<cartype>& CarTypeVec, map<string, car>& mapOrdernumToCar)
{
	double total_cost = 0;
    std::ofstream mechanism_trace;
    const char* trace_path = std::getenv("FDPR_MECHANISM_TRACE");
    if (trace_path && *trace_path) mechanism_trace.open(trace_path, std::ios::trunc);
    auto trace_items = [](std::ostream& out, const car& route) {
        out << "{";
        bool first = true;
        for (const auto& f : route.orderseq) {
            if (!first) out << ",";
            first = false;
            out << "\"" << f.ordernum << "\":" << f.tuo_last_packed;
        }
        out << "}";
    };
#ifdef FINAL_SKYLINE_DOWNSIZE
	const vector<orderdata> original_share_orders = ShareOrderVec;
#endif
	car firstcar, secondcar;
	vector<car> AvailableCarSeq;
	string this_order;
	CarSequence.clear();
	mapOrdernumToCar.erase(mapOrdernumToCar.begin(), mapOrdernumToCar.end());

	// 锟斤拷始锟斤拷未锟斤拷啥锟斤拷锟斤拷锟斤拷锟?
	// Initialize the distance hash before any pre-merge lookahead reads it.
	InitGlobalDistanceMap(DistanceVec);

	// 锟斤拷锟矫讹拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < nn; i++)
	{
		ShareOrderVec[i].priority = var[i];
	}
	sort(ShareOrderVec.begin(), ShareOrderVec.end(), comp);
	InitUnfinishedOrders(ShareOrderVec);

	// ========== 原锟斤拷锟斤拷锟斤拷锟斤拷锟竭硷拷锟斤拷锟斤拷全锟斤拷锟斤拷锟斤拷锟斤拷锟睫改ｏ拷 ==========
	g_dynamic_reuse_actions = 0;
	g_dynamic_retype_actions = 0;
	g_dynamic_open_actions = 0;
	g_dynamic_candidates = 0;
	g_dynamic_weight_rejects = 0;
	g_dynamic_order_limit_rejects = 0;
	g_dynamic_skyline_checks = 0;
	g_dynamic_capacity_rejects = 0;
	g_dynamic_aggregate_route_rejects = 0;
	g_dynamic_cost_prunes = 0;
	g_dynamic_beam_states_expanded = 0;
	g_dynamic_beam_peak_states = 1;
	g_dynamic_proposals_generated = 0;
	g_dynamic_proposal_actions = 0;
	g_joint_route_calls = 0;
	g_joint_route_successes = 0;
	g_joint_route_failures = 0;
	g_joint_primary_calls = 0;
	g_joint_primary_successes = 0;
	g_joint_primary_failures = 0;
	g_joint_block_orders_tested = 0;
	g_joint_pallet_calls = 0;
	g_joint_pallet_successes = 0;
	g_joint_pallet_failures = 0;
	g_joint_pallet_layout_attempts = 0;
	g_joint_skyline_cache_hits = 0;
	g_joint_skyline_cache_misses = 0;
	g_joint_primary_time_ns = 0;
	g_joint_pallet_time_ns = 0;

	if (g_dynamic_beam_width > 1) {
		if (!RunDynamicVehicleBeam(
			ShareOrderVec,
			CarTypeVec,
			DistanceVec,
			CarSequence,
			total_cost)) {
			return std::numeric_limits<double>::infinity();
		}
		for (const auto& route : CarSequence) {
			for (const auto& stored : route.orderseq) {
				mapOrdernumToCar[stored.ordernum] = route;
			}
		}
	}
	else {
		for (auto iter = ShareOrderVec.begin();
			iter != ShareOrderVec.end();
			++iter)
		{
			while (iter->tuoleft > 0) {
				const int quantity =
					DynamicFragmentQuantity(*iter, CarTypeVec);
				if (quantity <= 0) {
					return std::numeric_limits<double>::infinity();
				}

				DynamicVehicleAction action = SelectDynamicVehicleAction(
					*iter,
					quantity,
					CarSequence,
					CarTypeVec,
					DistanceVec);
				if (!action.feasible) {
					return std::numeric_limits<double>::infinity();
				}

                if (mechanism_trace) {
                    const bool opened = action.kind == DynamicVehicleActionKind::OpenNew;
                    mechanism_trace << std::setprecision(17)
                        << "{\"position\":" << std::distance(ShareOrderVec.begin(), iter)
                        << ",\"order\":\"" << iter->ordernum << "\""
                        << ",\"quantity\":" << quantity
                        << ",\"kind\":\"" << (opened ? "open" : (action.kind == DynamicVehicleActionKind::Retype ? "retype" : "reuse")) << "\""
                        << ",\"route_index\":" << (opened ? CarSequence.size() : action.route_index)
                        << ",\"delta\":" << action.delta_cost
                        << ",\"old_vehicle\":" << (opened ? 0.0 : CarSequence[action.route_index].thiscartype.type)
                        << ",\"new_vehicle\":" << action.resulting_route.thiscartype.type
                        << ",\"before\":";
                    if (opened) mechanism_trace << "{}"; else trace_items(mechanism_trace, CarSequence[action.route_index]);
                    mechanism_trace << ",\"after\":";
                    trace_items(mechanism_trace, action.resulting_route);
                    mechanism_trace << "}\n";
                }
				RecordSelectedAction(action.kind);
				total_cost += action.delta_cost;
				if (action.kind == DynamicVehicleActionKind::OpenNew) {
					CarSequence.push_back(action.resulting_route);
				}
				else {
					CarSequence[action.route_index] =
						action.resulting_route;
				}

				iter->tuo_last_packed = quantity;
				iter->weight_last_packed =
					static_cast<float>(
						quantity * iter->weightpertuo);
				iter->tuoleft -= quantity;
				iter->weightleft = static_cast<int>(
					std::max(
						0.0f,
						iter->tuoleft * iter->weightpertuo));
				iter->divided_flag =
					iter->tuoleft > 0 || iter->devisionflag;

				this_order = iter->ordernum;
				mapOrdernumToCar[this_order] =
					action.resulting_route;
			}
			RemoveProcessedOrder(*iter);
		}
	}

#if 0
	for (auto iter = ShareOrderVec.begin(); iter != ShareOrderVec.end(); iter++)
	{
		min_cost = 100000;
		bool car_exit;
		if (iter->devisionflag) // 锟斤拷锟阶?
		{
			firstcar = iter->SelectEmptyCar(CarTypeVec, CarSequence, 1, total_cost);
			for (auto dis_iter = DistanceVec.begin(); dis_iter != DistanceVec.end(); dis_iter++)
			{
				if (dis_iter->start == iter->start && dis_iter->end == iter->end)
				{
					total_cost += dis_iter->distance * firstcar.thiscartype.cost;
					firstcar.order_cost.push_back(dis_iter->distance * firstcar.thiscartype.cost);
				}
			}
			AvailableCarSeq = iter->SelectOneUsedCar(CarSequence, 1);
			secondcar = iter->SelectEmptyCar(CarTypeVec, CarSequence, 1, total_cost, DistanceVec);
			this_order = iter->ordernum;
			mapOrdernumToCar.insert(pair<string, car>(this_order, secondcar));
			AvailableCarSeq.push_back(secondcar);
			secondcar = iter->FindMinCost(DistanceVec, AvailableCarSeq, total_cost);
			iter->UpdateThisOrder();
			if (CarSequence.end() == find(CarSequence.begin(), CarSequence.end(), secondcar))
			{
				car_exit = 0;
				if (OrderCapFree(secondcar.orderseq.size()))
					secondcar.UpdateCapacity(*iter, car_exit);
				CarSequence.push_back(secondcar);
			}
			else
			{
				car_exit = 1;
				auto iter_car = find(CarSequence.begin(), CarSequence.end(), secondcar);
				if (OrderCapFree(iter_car->orderseq.size()))
					iter_car->UpdateCapacity(*iter, car_exit, secondcar);
			}
		}
		else if (!iter->devisionflag)  // 锟斤拷锟斤拷锟阶?
		{
			AvailableCarSeq = iter->SelectOneUsedCar(CarSequence, 1);
			firstcar = iter->SelectEmptyCar(CarTypeVec, CarSequence, 1, total_cost);
			this_order = iter->ordernum;
			mapOrdernumToCar.insert(pair<string, car>(this_order, firstcar));
			AvailableCarSeq.push_back(firstcar);
			firstcar = iter->FindMinCost(DistanceVec, AvailableCarSeq, total_cost);
			iter->UpdateThisOrder();
			if (CarSequence.end() == find(CarSequence.begin(), CarSequence.end(), firstcar))
			{
				car_exit = 0;
				if (OrderCapFree(firstcar.orderseq.size()))
					firstcar.UpdateCapacity(*iter, car_exit);
				CarSequence.push_back(firstcar);
			}
			else
			{
				car_exit = 1;
				auto iter_car = find(CarSequence.begin(), CarSequence.end(), firstcar);
				if (OrderCapFree(iter_car->orderseq.size()))
					iter_car->UpdateCapacity(*iter, car_exit, firstcar);
			}
		}
		else
		{
			std::cout << "-------------锟斤拷锟斤拷锟斤拷" << iter->ordernum << "devisionflag未锟斤拷锟斤拷-----------------";
		}
		RemoveProcessedOrder(*iter);
	}
#endif

	// ========== 锟斤拷锟斤拷锟睫改ｏ拷锟斤拷每锟斤拷锟斤拷锟斤拷orderseq执锟叫讹拷态锟斤拷锟斤拷锟斤拷锟斤拷锟?==========
#ifdef FINAL_SKYLINE_DOWNSIZE
	RepairMissingOrderCoverage(CarSequence, original_share_orders, CarTypeVec, DistanceVec);
#endif

	double total_cost_saved = 0.0; // 锟斤拷锟脚猴拷锟绞★拷锟斤拷艹杀锟?
	if (Gen_now >= 10000) {
		for (auto& car : CarSequence) { // 锟斤拷锟斤拷锟斤拷锟叫筹拷锟斤拷
			if (car.orderseq.empty()) continue; // 锟睫讹拷锟斤拷锟侥筹拷锟斤拷锟斤拷

			// 1. 锟斤拷锟藉车锟斤拷锟斤拷悖拷丶锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷业锟斤拷一锟铰ｏ拷锟斤拷锟斤拷锟斤拷锟轿拷锟揭伙拷锟斤拷锟斤拷锟斤拷锟斤拷锟姐）
			string car_start = car.orderseq[0].start;
			// 锟斤拷锟斤拷锟斤拷锟叫固讹拷锟斤拷悖拷锟街库）锟斤拷锟芥换为锟斤拷string car_start = "锟斤拷锟斤拷"; // 锟斤拷墓潭锟斤拷锟斤拷

			// 2. 锟斤拷取锟斤拷锟斤拷锟斤拷位锟斤拷锟斤拷杀锟?
			double unit_cost = car.thiscartype.cost;

			// 3. 锟斤拷锟斤拷原锟斤拷锟斤拷锟斤拷锟叫碉拷锟杰成憋拷锟斤拷锟斤拷原orderseq顺锟斤拷
			double origin_cost = CalcOriginOrderCost(car_start, car.orderseq, DistanceVec, unit_cost);

			// 4. 锟斤拷态锟斤拷锟斤拷锟斤拷锟斤拷颍玫锟斤拷露锟斤拷锟斤拷锟斤拷泻锟斤拷鲁杀锟?
	// 锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷pair锟斤拷锟斤拷值
			pair<vector<orderdata>, double> sort_result = DynamicNearestNeighborSort_Ningde(
				car_start, car.orderseq, DistanceVec, unit_cost);

			// 锟节讹拷锟斤拷锟斤拷通锟斤拷first/second锟斤拷取锟斤拷锟斤拷锟侥讹拷锟斤拷锟斤拷锟铰成憋拷
			vector<orderdata> sorted_orders = sort_result.first;  // 锟斤拷态锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷亩锟斤拷锟斤拷锟斤拷锟?
			double new_cost = sort_result.second;                 // 锟斤拷路锟斤拷锟斤拷锟杰成憋拷

			// 5. 锟缴憋拷锟皆比ｏ拷锟斤拷锟斤拷锟铰成憋拷 < 原锟缴憋拷时锟斤拷锟脚革拷锟铰讹拷锟斤拷锟斤拷锟叫和成憋拷
			if (new_cost < origin_cost && !sorted_orders.empty()) {
				// 锟斤拷锟斤拷锟绞★拷某杀锟?
				double cost_saved = origin_cost - new_cost;
				total_cost_saved += cost_saved;

				// ========== 锟斤拷锟铰筹拷锟斤拷锟侥讹拷锟斤拷锟斤拷锟叫和成憋拷 ==========
				// 锟芥换原锟斤拷锟斤拷锟斤拷锟斤拷为锟斤拷态锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
				// fix: enforce max 4 orders per vehicle after re-sort
				if (OrderCapExceeded(sorted_orders.size())) {
					sorted_orders.resize(g_max_orders_per_vehicle);
					car.FullFlag = 1;
				}
				car.orderseq = sorted_orders;
				if (OrderCapReached(car.orderseq.size())) car.FullFlag = 1;

				// 锟斤拷锟皆璷rder_cost锟斤拷锟斤拷锟铰硷拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥成憋拷锟斤拷锟斤拷锟斤拷顺锟斤拷
				car.order_cost.clear();
				string current_pos = car_start;
				for (const auto& order : car.orderseq) {
					// ======= 锟斤拷锟斤拷锟睫改猴拷锟斤拷麓锟斤拷锟斤拷 =======
					double dist_segment = GetDistance(current_pos, order.end, DistanceVec);
					double segment_cost = dist_segment * unit_cost;
					// ========================================
					car.order_cost.push_back(segment_cost);
					current_pos = order.end;
				}

				// 锟斤拷印锟斤拷志锟斤拷锟斤拷选锟斤拷锟斤拷锟节碉拷锟皆ｏ拷
				//cout << "锟斤拷锟斤拷锟斤拷锟脚成癸拷锟斤拷原锟缴憋拷=" << origin_cost << "锟斤拷锟铰成憋拷=" << new_cost << "锟斤拷锟斤拷省=" << cost_saved << endl;
			}
			//cout << "锟斤拷锟斤拷锟斤拷锟斤拷失锟杰ｏ拷原锟缴憋拷=" << origin_cost << "锟斤拷锟铰成憋拷=" << new_cost << endl;
			// 锟斤拷锟铰成憋拷锟斤拷原锟缴憋拷锟斤拷锟斤拷锟斤拷锟轿猴拷锟睫改ｏ拷锟斤拷锟斤拷原锟斤拷锟斤拷锟斤拷锟斤拷
		}
	}
	// ========== 同锟斤拷锟斤拷锟斤拷全锟斤拷锟杰成憋拷 ==========
	//total_cost -= total_cost_saved; // 锟杰成憋拷 = 原锟缴憋拷 - 锟斤拷锟脚斤拷省锟侥成憋拷
	//std::cout << "鏈€浼樿В鍊硷細" << total_cost << std::endl;
	// ========== 原锟叫的筹拷锟斤拷锟斤拷锟斤拷锟竭硷拷锟斤拷锟斤拷锟斤拷锟斤拷 ==========
#ifdef FINAL_SKYLINE_DOWNSIZE
	// Rebuild every final route cost from the final vehicle type and the same
	// nearest-neighbour visit rule used by FindMinCost. Incremental order_cost
	// entries can be incomplete for the first fragment of a split order.
	total_cost = FinalizeRoutesAndCalculateCost(
		CarSequence, CarTypeVec, DistanceVec);
#else
	AdjustCarSequence(CarSequence, CarTypeVec);
#endif

	return total_cost;
}

double randnorm(double miu, double score)
{
	return miu + score * sqrt(-2 * log(rand() / (RAND_MAX + 1.0))) * cos(2 * PI * rand() / (RAND_MAX + 1.0));                 //by lyl
}

double JSP2(double** Tdata, int* var, int Jnum, int Mnum)  //Operation based
{
	//Jnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷Mnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷也锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟斤拷
	//Tdata[i][j * 2 + k]: i锟斤拷锟斤拷  锟斤拷j锟斤拷锟斤拷锟接︼拷锟斤拷锟斤拷锟轿猭=0  锟斤拷j锟斤拷锟斤拷锟接χ达拷锟绞憋拷锟轿猭=1时锟斤拷
	int* geneO = new int[Jnum];           //锟芥储每锟斤拷锟斤拷锟斤拷执锟叫碉拷锟节硷拷锟斤拷

	int Max_ET;
	int** ST = new int* [Jnum];                 //锟斤拷始时锟斤拷徒锟斤拷锟绞憋拷锟?
	for (int i = 0; i < Jnum; i++)
		ST[i] = new int[Mnum];
	int** ET = new int* [Jnum];
	for (int i = 0; i < Jnum; i++)
		ET[i] = new int[Mnum];

	int* M = new int[Jnum * Mnum];                //锟芥储每锟斤拷锟斤拷锟斤拷锟侥碉拷锟斤拷锟斤拷锟斤拷
	int* Mflag = new int[Mnum];                     //锟斤拷锟矫匡拷锟斤拷锟斤拷锟街达拷锟斤拷硕锟斤拷俟锟斤拷锟?

	for (int i = 0; i < Jnum; i++)                    //锟斤拷始锟斤拷
		geneO[i] = -1;
	for (int i = 0; i < Jnum; i++)
		for (int j = 0; j < Mnum; j++)
			ST[i][j] = ET[i][j] = 0;
	for (int i = 0; i < Mnum * Jnum; i++)
		M[i] = 0;
	for (int i = 0; i < Mnum; i++)
		Mflag[i] = 0;

	int CJ, CM, CO, Cprev, flag;                           //CJ锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷CO锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷牛锟紺M锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷Cprev锟斤拷锟斤拷锟斤拷录前锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < Jnum * Mnum; i++)
	{
		CJ = var[i] / Mnum;                                  //var[i]为0锟斤拷Jnum*Mnum锟斤拷锟斤拷锟叫ｏ拷锟斤拷锟斤拷锟角筹拷锟斤拷Mnum锟斤拷为锟斤拷锟斤拷锟斤拷x锟斤拷锟斤拷锟斤拷锟斤拷去锟斤拷锟矫碉拷Mnum锟斤拷x锟斤拷锟斤拷锟轿碉拷锟斤拷
		geneO[CJ] ++;
		CO = geneO[CJ];
		CM = Tdata[CJ][CO * 2];
		Cprev = CO - 1;
		if (Cprev < 0)           //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)                       //锟斤拷指锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
			{
				ST[CJ][CO] = 0;
				ET[CJ][CO] = Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = CJ * Mnum + CO;
			}
			else
			{
				//锟斤拷指锟斤拷锟斤拷锟斤拷锟侥碉拷一锟斤拷锟斤拷锟斤拷始时锟斤拷锟斤拷锟斤拷CJ锟斤拷执锟斤拷时锟戒，锟斤拷山锟紺J锟斤拷锟斤拷锟斤拷锟斤拷牡锟揭晃伙拷锟?
				if (ST[M[CM * Jnum] / Mnum][M[CM * Jnum] % Mnum] >= Tdata[CJ][CO * 2 + 1])
				{
					ST[CJ][CO] = 0;
					ET[CJ][CO] = Tdata[CJ][CO * 2 + 1];
					for (int k = Mflag[CM]; k > 0; k--)
						M[CM * Jnum + k] = M[CM * Jnum + (k - 1)];
					M[CM * Jnum] = CJ * Mnum + CO;
				}
				else
				{
					//锟斤拷锟斤拷锟街革拷锟斤拷锟斤拷锟斤拷牡锟絢锟斤拷锟斤拷锟斤拷始时锟斤拷锟斤拷锟斤拷CJ锟斤拷执锟斤拷时锟戒，
					//锟揭碉拷k锟斤拷锟斤拷始时锟斤拷偷锟絢-1锟斤拷锟斤拷锟斤拷锟绞憋拷锟斤拷锟斤拷锟斤拷锟紺J锟斤拷执锟斤拷时锟戒，
					//锟斤拷山锟紺J锟斤拷锟斤拷锟斤拷锟斤拷牡锟絢位锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
					flag = 0;
					for (int k = 1; k < Mflag[CM]; k++)
					{
						if (ST[M[CM * Jnum + k] / Mnum][M[CM * Jnum + k] % Mnum] - ET[M[CM * Jnum + (k - 1)] / Mnum][M[CM * Jnum + (k - 1)] % Mnum]
							>= Tdata[CJ][CO * 2 + 1])
						{
							ST[CJ][CO] = ET[M[CM * Jnum + (k - 1)] / Mnum][M[CM * Jnum + (k - 1)] % Mnum];
							ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
							for (int l = Mflag[CM]; l > k; l--)
								M[CM * Jnum + l] = M[CM * Jnum + (l - 1)];
							M[CM * Jnum + k] = CJ * Mnum + CO;
							flag = 1;
							break;
						}
					}
					//锟斤拷锟斤拷锟矫伙拷每锟较讹拷刹锟斤拷耄拷锟紺J锟脚碉拷锟斤拷锟斤拷锟斤拷锟斤拷锟揭晃?
					if (flag == 0)
					{
						ST[CJ][CO] = ET[M[CM * Jnum + (Mflag[CM] - 1)] / Mnum][M[CM * Jnum + (Mflag[CM] - 1)] % Mnum];
						ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
						M[CM * Jnum + Mflag[CM]] = CJ * Mnum + CO;
					}
				}
			}
		}
		else    //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)        //锟斤拷指锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
			{
				ST[CJ][CO] = ET[CJ][Cprev];
				ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = CJ * Mnum + CO;
			}
			else
			{
				//锟斤拷锟斤拷前锟斤拷锟斤拷锟斤拷执锟叫斤拷锟斤拷时锟斤拷锟斤拷锟斤拷锟铰ｏ拷锟斤拷指锟斤拷锟斤拷锟斤拷锟侥碉拷一锟斤拷锟斤拷锟斤拷始时锟斤拷锟斤拷锟斤拷CJ锟斤拷执锟斤拷时锟戒，锟斤拷山锟紺J锟斤拷锟斤拷锟斤拷锟斤拷牡锟揭晃伙拷锟?
				if (ST[M[CM * Jnum] / Mnum][M[CM * Jnum] % Mnum] - ET[CJ][Cprev] >= Tdata[CJ][CO * 2 + 1])
				{
					ST[CJ][CO] = ET[CJ][Cprev];
					ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
					for (int k = Mflag[CM]; k > 0; k--)
						M[CM * Jnum + k] = M[CM * Jnum + (k - 1)];
					M[CM * Jnum] = CJ * Mnum + CO;
				}
				else
				{
					//锟斤拷锟斤拷锟街革拷锟斤拷锟斤拷锟斤拷牡锟絢锟斤拷锟斤拷锟斤拷始时锟斤拷锟斤拷锟斤拷CJ锟斤拷执锟斤拷时锟戒，
					//锟揭碉拷k锟斤拷锟斤拷始时锟斤拷偷锟絢-1锟斤拷锟斤拷锟斤拷锟绞憋拷锟斤拷锟斤拷锟斤拷k锟斤拷锟斤拷始时锟斤拷锟紺J前锟斤拷锟斤拷锟斤拷锟斤拷锟绞憋拷锟斤拷锟斤拷锟斤拷锟斤拷锟紺J锟斤拷执锟斤拷时锟戒，
					//锟斤拷山锟紺J锟斤拷锟斤拷锟斤拷锟斤拷牡锟絢位锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?
					flag = 0;
					for (int k = 1; k < Mflag[CM]; k++)
					{
						if (ST[M[CM * Jnum + k] / Mnum][M[CM * Jnum + k] % Mnum] - max(ET[M[CM * Jnum + (k - 1)] / Mnum][M[CM * Jnum + (k - 1)] % Mnum],
							ET[CJ][Cprev]) >= Tdata[CJ][CO * 2 + 1])
						{
							ST[CJ][CO] = max(ET[CJ][Cprev], ET[M[CM * Jnum + (k - 1)] / Mnum][M[CM * Jnum + (k - 1)] % Mnum]);
							ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
							for (int l = Mflag[CM]; l > k; l--)
								M[CM * Jnum + l] = M[CM * Jnum + (l - 1)];
							M[CM * Jnum + k] = CJ * Mnum + CO;
							flag = 1;
							break;
						}
					}
					//锟斤拷锟斤拷锟矫伙拷每锟较讹拷刹锟斤拷耄拷锟紺J锟脚碉拷锟斤拷锟斤拷锟斤拷锟斤拷锟揭晃?
					if (flag == 0)
					{
						ST[CJ][CO] = max(ET[CJ][Cprev], ET[M[CM * Jnum + (Mflag[CM] - 1)] / Mnum][M[CM * Jnum + (Mflag[CM] - 1)] % Mnum]);
						ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
						M[CM * Jnum + Mflag[CM]] = CJ * Mnum + CO;
					}
				}
			}
		}
		Mflag[CM] ++;          //每锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷应锟侥伙拷锟斤拷执锟斤拷锟斤拷锟斤拷锟斤拷+1
	}

	Max_ET = 0;
	for (int i = 0; i < Jnum; i++)
		if (ET[i][Mnum - 1] > Max_ET)
			Max_ET = ET[i][Mnum - 1];

	delete[] geneO;
	for (int i = 0; i < Jnum; i++)
		delete[] ST[i];
	delete[] ST;
	for (int i = 0; i < Jnum; i++)
		delete[] ET[i];
	delete[] ET;

	delete[] M;
	delete[] Mflag;

	return Max_ET;
}

double JSP3(double** Tdata, int* var, int Jnum, int Mnum)              //GT algorithm
{
	//Jnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷Mnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷也锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟斤拷
	//Tdata[i][j * 2 + k]: i锟斤拷锟斤拷  锟斤拷j锟斤拷锟斤拷锟接︼拷锟斤拷锟斤拷锟轿猭=0  锟斤拷j锟斤拷锟斤拷锟接χ达拷锟绞憋拷锟轿猭=1时锟斤拷
	//CJ锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷CO锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷牛锟紺M锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷Cprev锟斤拷锟斤拷锟斤拷录前锟斤拷锟斤拷锟斤拷
	int CJ, CM, Cprev, CO, flag;
	int m, f, prior, prior_count;

	int Rsize;                 //setR锟斤拷锟斤拷元锟截革拷锟斤拷锟斤拷setR锟斤拷锟斤拷锟斤拷录锟斤拷前锟斤拷前锟斤拷锟斤拷锟斤拷目傻锟斤拷锟斤拷锟斤拷锟?
	int* setR = new int[Jnum * Mnum];         //scheduable operations without predecessors
	int* geneO = new int[Jnum];                      //锟芥储每锟斤拷锟斤拷锟斤拷执锟叫碉拷锟节硷拷锟斤拷

	int Max_ET;
	int* ST = new int[Jnum * Mnum];                //锟芥储每锟斤拷锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷目锟绞硷拷徒锟斤拷锟绞憋拷锟?
	int* ET = new int[Jnum * Mnum];

	for (int i = 0; i < Jnum * Mnum; i++)             //  i / Mnum锟斤拷i锟侥癸拷锟斤拷锟脚ｏ拷i % Mnum锟斤拷i锟侥癸拷锟斤拷锟?
	{
		ST[i] = 0;
		ET[i] = Tdata[i / Mnum][(i % Mnum) * 2 + 1];
	}

	for (int i = 0; i < Jnum; i++)
		geneO[i] = 0;

	int* M = new int[Jnum * Mnum];             //锟芥储每锟斤拷锟斤拷锟斤拷锟叫的碉拷锟斤拷锟斤拷锟斤拷
	int* Mflag = new int[Mnum];                  //锟芥储每锟斤拷锟斤拷锟斤拷锟斤拷前执锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < Mnum * Jnum; i++)
		M[i] = 0;
	for (int i = 0; i < Mnum; i++)
		Mflag[i] = 0;

	//Initialize Rset锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥碉拷一锟斤拷锟斤拷锟斤拷锟斤拷锟絪etR锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟剿滴猧 * Mnum
	Rsize = 0;
	for (int i = 0; i < Jnum; i++)
	{
		setR[Rsize] = i * Mnum;
		Rsize++;
	}
	while (Rsize > 0)                      //锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷未锟斤拷锟斤拷锟斤拷
	{
		//GT Step2         选锟斤拷锟斤拷锟斤拷R锟叫癸拷锟斤拷锟斤拷指锟斤拷锟侥撅拷锟斤拷锟斤拷锟斤拷锟斤拷锟绞憋拷锟侥伙拷锟斤拷m锟斤拷f锟斤拷录锟斤拷锟斤拷执锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷时锟斤拷
		f = 32767; m = -1;
		for (int i = 0; i < Rsize; i++)
		{
			CJ = setR[i];
			if (ET[CJ] < f)
			{
				f = ET[CJ];
				m = Tdata[CJ / Mnum][(CJ % Mnum) * 2];
			}
		}
		//GT Step3.1-3.2             锟斤拷锟斤拷选锟斤拷锟侥伙拷锟斤拷m锟斤拷寻锟斤拷锟斤拷要锟斤拷前锟斤拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟缴憋拷锟斤拷var[i]锟斤拷锟斤拷
		prior = 0; prior_count = 0; CM = -1;             //锟斤拷时锟斤拷锟斤拷CM锟斤拷录锟斤拷选锟斤拷锟侥癸拷锟斤拷锟斤拷setR锟斤拷位锟斤拷
		for (int i = 0; i < Rsize; i++)
		{
			CJ = setR[i];
			//Identify the operation such that CJ requires machine m and st[CJ] < f
			//锟斤拷A hybrid particle swarm optimization for job shop scheduling problem锟叫匡拷锟揭碉拷锟矫诧拷锟斤拷锟铰硷拷锟?
			if (Tdata[CJ / Mnum][(CJ % Mnum) * 2] == m && ST[CJ] < f && var[CJ] >= prior)
			{
				prior = var[CJ];
				prior_count = CJ;
				CM = i;
			}
		}
		//GT Step3.3
		for (int i = CM + 1; i < Rsize; i++)         //adjusting setR to delete CJ
			setR[i - 1] = setR[i];
		Rsize--;
		//GT Step3.4: Schedule CJ
		CJ = prior_count / Mnum;        //cj: prior_count / Mnum, co: prior_count % Mnum          prior_count锟斤拷为锟斤拷要锟斤拷锟饺碉拷锟斤拷锟斤拷锟?
		CO = prior_count % Mnum;
		CM = Tdata[CJ][CO * 2];
		Cprev = CO - 1;
		//锟斤拷锟饺诧拷锟斤拷锟斤拷JSP2锟斤拷锟斤拷锟叫的诧拷锟斤拷一锟斤拷
		if (Cprev < 0)           //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)
			{
				ST[prior_count] = 0;                                         //prior_count = CJ * Mnum + CO
				ET[prior_count] = Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = prior_count;
			}
			else
			{
				if (ST[M[CM * Jnum]] >= Tdata[CJ][CO * 2 + 1])
				{
					ST[prior_count] = 0;
					ET[prior_count] = Tdata[CJ][CO * 2 + 1];
					for (int k = Mflag[CM]; k > 0; k--)
						M[CM * Jnum + k] = M[CM * Jnum + (k - 1)];
					M[CM * Jnum] = prior_count;
				}
				else
				{
					flag = 0;
					for (int k = 1; k < Mflag[CM]; k++)
					{
						if (ST[M[CM * Jnum + k]] - ET[M[CM * Jnum + (k - 1)]] >= Tdata[CJ][CO * 2 + 1])
						{
							ST[prior_count] = ET[M[CM * Jnum + (k - 1)]];
							ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
							for (int l = Mflag[CM]; l > k; l--)
								M[CM * Jnum + l] = M[CM * Jnum + (l - 1)];
							M[CM * Jnum + k] = prior_count;
							flag = 1;
							break;
						}
					}
					if (flag == 0)
					{
						ST[prior_count] = ET[M[CM * Jnum + (Mflag[CM] - 1)]];
						ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
						M[CM * Jnum + Mflag[CM]] = prior_count;
					}
				}
			}
		}
		else    //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)
			{
				ST[prior_count] = ET[CJ * Mnum + Cprev];
				ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = prior_count;
			}
			else
			{
				if (ST[M[CM * Jnum]] - ET[CJ * Mnum + Cprev] >= Tdata[CJ][CO * 2 + 1])
				{
					ST[prior_count] = ET[CJ * Mnum + Cprev];
					ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
					for (int k = Mflag[CM]; k > 0; k--)
						M[CM * Jnum + k] = M[CM * Jnum + (k - 1)];
					M[CM * Jnum] = prior_count;
				}
				else
				{
					flag = 0;
					for (int k = 1; k < Mflag[CM]; k++)
					{
						if (ST[M[CM * Jnum + k]] - max(ET[M[CM * Jnum + (k - 1)]], ET[CJ * Mnum + Cprev]) >= Tdata[CJ][CO * 2 + 1])
						{
							ST[prior_count] = max(ET[CJ * Mnum + Cprev], ET[M[CM * Jnum + (k - 1)]]);
							ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
							for (int l = Mflag[CM]; l > k; l--)
								M[CM * Jnum + l] = M[CM * Jnum + (l - 1)];
							M[CM * Jnum + k] = prior_count;
							flag = 1;
							break;
						}
					}
					if (flag == 0)
					{
						ST[prior_count] = max(ET[CJ * Mnum + Cprev], ET[M[CM * Jnum + (Mflag[CM] - 1)]]);
						ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
						M[CM * Jnum + Mflag[CM]] = prior_count;
					}
				}
			}
		}
		Mflag[CM] ++;

		//GT Step4 (CJ has deleted from setR in Step 3.3)
		//每锟斤拷锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷setR锟斤拷删锟斤拷锟斤拷锟斤拷Step3.3锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟侥猴拷坦锟斤拷锟斤拷锟斤拷setR
		geneO[CJ] ++;
		if (geneO[CJ] < Mnum)
		{
			setR[Rsize] = prior_count + 1;
			Rsize++;
		}
	}

	Max_ET = 0;
	for (int i = 0; i < Jnum; i++)
		if (ET[i * Mnum + Mnum - 1] > Max_ET)
			Max_ET = ET[i * Mnum + Mnum - 1];

	delete[] setR;
	delete[] geneO;

	delete[] ST;
	delete[] ET;

	delete[] M;
	delete[] Mflag;

	return Max_ET;
}

double JSP4(double** Tdata, int* var, int Jnum, int Mnum)          //锟斤拷锟斤拷锟斤拷平锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟角革拷evaluation锟斤拷C++锟斤拷
{
	int* Seed = new int[Jnum * Mnum];
	int* Boundbed = new int[Jnum * Mnum];
	int* Sequence = new int[Jnum * Mnum];

	int* Mstep = new int[Mnum];
	int* Jstep = new int[Jnum];
	int* T_job = new int[Jnum];
	int* T_machine = new int[Mnum * Jnum];

	for (int i = 0; i < Mnum; i++)
		Mstep[i] = 0;
	for (int i = 0; i < Jnum; i++)
		Jstep[i] = T_job[i] = 0;
	for (int i = 0; i < Mnum * Jnum; i++)
		T_machine[i] = 0;

	for (int i = 0; i < Jnum * Mnum; i++)
		Seed[i] = var[i];
	for (int i = 0; i < Jnum; i++)
		heap_sort(Seed + i * Mnum, Mnum);

	for (int i = 0; i < Jnum; i++)
		for (int j = 0; j < Mnum; j++)
			Boundbed[(int)Tdata[i][j * 2] * Jnum + i] = Seed[i * Mnum + j];

	for (int i = 0; i < Jnum; i++)
		for (int j = 0; j < Mnum; j++)
			Sequence[j * Jnum + i] = i;

	for (int i = 0; i < Mnum; i++)
		heap_sort(Boundbed + i * Jnum, Sequence + i * Jnum, Jnum);

	int stopflag = 0;
	int st = 0;
	while (stopflag == 0)
	{
		for (int i = 0; i < Mnum; i++)
		{
			if (Mstep[i] < Jnum)
			{
				int j = Sequence[i * Jnum + Mstep[i]];
				if (i == Tdata[j][Jstep[j] * 2])
				{
					if (Mstep[i] == 0)
						st = max(0, T_job[j]);
					else
						st = max(T_machine[i * Jnum + Mstep[i] - 1], T_job[j]);
					T_machine[i * Jnum + Mstep[i]] = st + Tdata[j][Jstep[j] * 2 + 1];
					T_job[j] = T_machine[i * Jnum + Mstep[i]];
					Jstep[j] ++;
					Mstep[i] ++;
				}
			}
		}
		int sum = 0;
		for (int i = 0; i < Mnum; i++)
			sum += Mstep[i];
		if (sum == Jnum * Mnum)
			stopflag = 1;
	}

	double MaxET = 0;
	for (int i = 0; i < Mnum; i++)
		if (T_machine[i * Jnum + Jnum - 1] > MaxET)
			MaxET = T_machine[i * Jnum + Jnum - 1];

	delete[] Seed;
	delete[] Boundbed;
	delete[] Sequence;
	delete[] Mstep;
	delete[] Jstep;
	delete[] T_job;
	delete[] T_machine;
	return MaxET;
}

//sort
void heap_adjust(int* num, int s, int len)
{
	double temp = num[s];
	for (int i = 2 * s + 1; i < len; i = 2 * i + 1)
	{
		if (i < (len - 1) && num[i] < num[i + 1])
			i++;
		if (temp > num[i])
			break;
		num[s] = num[i];
		s = i;
	}
	num[s] = temp;
}

void heap_sort(int* num, int len)
{
	int i;
	double temp;
	for (i = len / 2 - 1; i >= 0; i--)
		heap_adjust(num, i, len);
	for (i = len - 1; i > 0; i--)
	{
		temp = num[0];
		num[0] = num[i];
		num[i] = temp;
		heap_adjust(num, 0, i);
	}
}

void heap_sort_double(double* num1, int* num2, int len)
{
	int i;
	double temp1;
	double temp2;
	for (i = len / 2 - 1; i >= 0; i--)
		heap_adjust_double(num1, num2, i, len);
	for (i = len - 1; i > 0; i--)
	{
		temp1 = num1[0];
		num1[0] = num1[i];
		num1[i] = temp1;
		temp2 = num2[0];
		num2[0] = num2[i];
		num2[i] = temp2;
		heap_adjust_double(num1, num2, 0, i);
	}
}

void heap_adjust_double(double* num1, int* num2, int s, int len)
{
	double temp1 = num1[s];
	double temp2 = num2[s];
	for (int i = 2 * s + 1; i < len; i = 2 * i + 1)
	{
		if (i < (len - 1) && num1[i] < num1[i + 1])
			i++;
		if (temp1 > num1[i])
			break;
		num1[s] = num1[i];
		num2[s] = num2[i];
		s = i;
	}
	num1[s] = temp1;
	num2[s] = temp2;
}


//inline sort two array
void heap_adjust(int* num1, int* num2, int s, int len)
{
	double temp1 = num1[s];
	double temp2 = num2[s];
	for (int i = 2 * s + 1; i < len; i = 2 * i + 1)
	{
		if (i < (len - 1) && num1[i] < num1[i + 1])
			i++;
		if (temp1 > num1[i])
			break;
		num1[s] = num1[i];
		num2[s] = num2[i];
		s = i;
	}
	num1[s] = temp1;
	num2[s] = temp2;
}

void heap_sort(int* num1, int* num2, int len)
{
	int i;
	double temp1;
	double temp2;
	for (i = len / 2 - 1; i >= 0; i--)
		heap_adjust(num1, num2, i, len);
	for (i = len - 1; i > 0; i--)
	{
		temp1 = num1[0];
		num1[0] = num1[i];
		num1[i] = temp1;
		temp2 = num2[0];
		num2[0] = num2[i];
		num2[i] = temp2;
		heap_adjust(num1, num2, 0, i);
	}
}


double JSP5(double** Tdata, int* var, int Jnum, int Mnum)  //Operation based
{
	//Jnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷Mnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷也锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟斤拷
	//Tdata[i][j * 2 + k]: i锟斤拷锟斤拷  锟斤拷j锟斤拷锟斤拷锟接︼拷锟斤拷锟斤拷锟轿猭=0  锟斤拷j锟斤拷锟斤拷锟接χ达拷锟绞憋拷锟轿猭=1时锟斤拷
	int* geneO = new int[Jnum];           //锟芥储每锟斤拷锟斤拷锟斤拷执锟叫碉拷锟节硷拷锟斤拷

	int Max_ET;
	int** ST = new int* [Jnum];                 //锟斤拷始时锟斤拷徒锟斤拷锟绞憋拷锟?
	for (int i = 0; i < Jnum; i++)
		ST[i] = new int[Mnum];
	int** ET = new int* [Jnum];
	for (int i = 0; i < Jnum; i++)
		ET[i] = new int[Mnum];

	int* M = new int[Jnum * Mnum];                //锟芥储每锟斤拷锟斤拷锟斤拷锟侥碉拷锟斤拷锟斤拷锟斤拷
	int* Mflag = new int[Mnum];                     //锟斤拷锟矫匡拷锟斤拷锟斤拷锟街达拷锟斤拷硕锟斤拷俟锟斤拷锟?

	for (int i = 0; i < Jnum; i++)                    //锟斤拷始锟斤拷
		geneO[i] = -1;
	for (int i = 0; i < Jnum; i++)
		for (int j = 0; j < Mnum; j++)
			ST[i][j] = ET[i][j] = 0;
	for (int i = 0; i < Mnum * Jnum; i++)
		M[i] = 0;
	for (int i = 0; i < Mnum; i++)
		Mflag[i] = 0;

	int CJ, CM, CO, Cprev, flag;                           //CJ锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷CO锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷牛锟紺M锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷Cprev锟斤拷锟斤拷锟斤拷录前锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < Jnum * Mnum; i++)
	{
		CJ = var[i] / Mnum;                                  //var[i]为0锟斤拷Jnum*Mnum锟斤拷锟斤拷锟叫ｏ拷锟斤拷锟斤拷锟角筹拷锟斤拷Mnum锟斤拷为锟斤拷锟斤拷锟斤拷x锟斤拷锟斤拷锟斤拷锟斤拷去锟斤拷锟矫碉拷Mnum锟斤拷x锟斤拷锟斤拷锟轿碉拷锟斤拷
		geneO[CJ] ++;
		CO = geneO[CJ];
		CM = Tdata[CJ][CO * 2];
		Cprev = CO - 1;
		if (Cprev < 0)           //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)                       //锟斤拷指锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
			{
				ST[CJ][CO] = 0;
				ET[CJ][CO] = Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = CJ * Mnum + CO;
			}
			else
			{
				ST[CJ][CO] = ET[M[CM * Jnum + (Mflag[CM] - 1)] / Mnum][M[CM * Jnum + (Mflag[CM] - 1)] % Mnum];
				ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum + Mflag[CM]] = CJ * Mnum + CO;
			}
		}
		else    //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)        //锟斤拷指锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
			{
				ST[CJ][CO] = ET[CJ][Cprev];
				ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = CJ * Mnum + CO;
			}
			else
			{
				ST[CJ][CO] = max(ET[CJ][Cprev], ET[M[CM * Jnum + (Mflag[CM] - 1)] / Mnum][M[CM * Jnum + (Mflag[CM] - 1)] % Mnum]);
				ET[CJ][CO] = ST[CJ][CO] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum + Mflag[CM]] = CJ * Mnum + CO;
			}
		}
		Mflag[CM] ++;          //每锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷应锟侥伙拷锟斤拷执锟斤拷锟斤拷锟斤拷锟斤拷+1
	}

	Max_ET = 0;
	for (int i = 0; i < Jnum; i++)
		if (ET[i][Mnum - 1] > Max_ET)
			Max_ET = ET[i][Mnum - 1];

	delete[] geneO;
	for (int i = 0; i < Jnum; i++)
		delete[] ST[i];
	delete[] ST;
	for (int i = 0; i < Jnum; i++)
		delete[] ET[i];
	delete[] ET;

	delete[] M;
	delete[] Mflag;

	return Max_ET;
}

double JSP6(double** Tdata, int* var, int Jnum, int Mnum)              //GT algorithm
{
	//Jnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷Mnum锟斤拷示锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷也锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟斤拷
	//Tdata[i][j * 2 + k]: i锟斤拷锟斤拷  锟斤拷j锟斤拷锟斤拷锟接︼拷锟斤拷锟斤拷锟轿猭=0  锟斤拷j锟斤拷锟斤拷锟接χ达拷锟绞憋拷锟轿猭=1时锟斤拷
	//CJ锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷CO锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷牛锟紺M锟斤拷锟斤拷锟斤拷录锟斤拷锟斤拷锟脚ｏ拷Cprev锟斤拷锟斤拷锟斤拷录前锟斤拷锟斤拷锟斤拷
	int CJ, CM, Cprev, CO, flag;
	int m, f, prior, prior_count;

	int Rsize;                 //setR锟斤拷锟斤拷元锟截革拷锟斤拷锟斤拷setR锟斤拷锟斤拷锟斤拷录锟斤拷前锟斤拷前锟斤拷锟斤拷锟斤拷目傻锟斤拷锟斤拷锟斤拷锟?
	int* setR = new int[Jnum * Mnum];         //scheduable operations without predecessors
	int* geneO = new int[Jnum];                      //锟芥储每锟斤拷锟斤拷锟斤拷执锟叫碉拷锟节硷拷锟斤拷

	int Max_ET;
	int* ST = new int[Jnum * Mnum];                //锟芥储每锟斤拷锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷目锟绞硷拷徒锟斤拷锟绞憋拷锟?
	int* ET = new int[Jnum * Mnum];

	for (int i = 0; i < Jnum * Mnum; i++)             //  i / Mnum锟斤拷i锟侥癸拷锟斤拷锟脚ｏ拷i % Mnum锟斤拷i锟侥癸拷锟斤拷锟?
	{
		ST[i] = 0;
		ET[i] = Tdata[i / Mnum][(i % Mnum) * 2 + 1];
	}

	for (int i = 0; i < Jnum; i++)
		geneO[i] = 0;

	int* M = new int[Jnum * Mnum];             //锟芥储每锟斤拷锟斤拷锟斤拷锟叫的碉拷锟斤拷锟斤拷锟斤拷
	int* Mflag = new int[Mnum];                  //锟芥储每锟斤拷锟斤拷锟斤拷锟斤拷前执锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < Mnum * Jnum; i++)
		M[i] = 0;
	for (int i = 0; i < Mnum; i++)
		Mflag[i] = 0;

	//Initialize Rset锟斤拷锟斤拷每锟斤拷锟斤拷锟斤拷锟侥碉拷一锟斤拷锟斤拷锟斤拷锟斤拷锟絪etR锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟剿滴猧 * Mnum
	Rsize = 0;
	for (int i = 0; i < Jnum; i++)
	{
		setR[Rsize] = i * Mnum;
		Rsize++;
	}
	while (Rsize > 0)                      //锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷未锟斤拷锟斤拷锟斤拷
	{
		//GT Step2         选锟斤拷锟斤拷锟斤拷R锟叫癸拷锟斤拷锟斤拷指锟斤拷锟侥撅拷锟斤拷锟斤拷锟斤拷锟斤拷锟绞憋拷锟侥伙拷锟斤拷m锟斤拷f锟斤拷录锟斤拷锟斤拷执锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷时锟斤拷
		f = 32767; m = -1;
		for (int i = 0; i < Rsize; i++)
		{
			CJ = setR[i];
			if (ET[CJ] < f)
			{
				f = ET[CJ];
				m = Tdata[CJ / Mnum][(CJ % Mnum) * 2];
			}
		}
		//GT Step3.1-3.2             锟斤拷锟斤拷选锟斤拷锟侥伙拷锟斤拷m锟斤拷寻锟斤拷锟斤拷要锟斤拷前锟斤拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟侥癸拷锟斤拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟缴憋拷锟斤拷var[i]锟斤拷锟斤拷
		prior = 0; prior_count = 0; CM = -1;             //锟斤拷时锟斤拷锟斤拷CM锟斤拷录锟斤拷选锟斤拷锟侥癸拷锟斤拷锟斤拷setR锟斤拷位锟斤拷
		for (int i = 0; i < Rsize; i++)
		{
			CJ = setR[i];
			//Identify the operation such that CJ requires machine m and st[CJ] < f
			//锟斤拷A hybrid particle swarm optimization for job shop scheduling problem锟叫匡拷锟揭碉拷锟矫诧拷锟斤拷锟铰硷拷锟?
			if (Tdata[CJ / Mnum][(CJ % Mnum) * 2] == m && ST[CJ] < f && var[CJ] >= prior)
			{
				prior = var[CJ];
				prior_count = CJ;
				CM = i;
			}
		}
		//GT Step3.3
		for (int i = CM + 1; i < Rsize; i++)         //adjusting setR to delete CJ
			setR[i - 1] = setR[i];
		Rsize--;
		//GT Step3.4: Schedule CJ
		CJ = prior_count / Mnum;        //cj: prior_count / Mnum, co: prior_count % Mnum          prior_count锟斤拷为锟斤拷要锟斤拷锟饺碉拷锟斤拷锟斤拷锟?
		CO = prior_count % Mnum;
		CM = Tdata[CJ][CO * 2];
		Cprev = CO - 1;
		//锟斤拷锟饺诧拷锟斤拷锟斤拷JSP2锟斤拷锟斤拷锟叫的诧拷锟斤拷一锟斤拷
		if (Cprev < 0)           //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)
			{
				ST[prior_count] = 0;                                         //prior_count = CJ * Mnum + CO
				ET[prior_count] = Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = prior_count;
			}
			else
			{
				ST[prior_count] = ET[M[CM * Jnum + (Mflag[CM] - 1)]];
				ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum + Mflag[CM]] = prior_count;
			}
		}
		else    //锟斤拷前锟斤拷锟斤拷锟斤拷
		{
			if (Mflag[CM] == 0)
			{
				ST[prior_count] = ET[CJ * Mnum + Cprev];
				ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum] = prior_count;
			}
			else
			{
				ST[prior_count] = max(ET[CJ * Mnum + Cprev], ET[M[CM * Jnum + (Mflag[CM] - 1)]]);
				ET[prior_count] = ST[prior_count] + Tdata[CJ][CO * 2 + 1];
				M[CM * Jnum + Mflag[CM]] = prior_count;
			}
		}
		Mflag[CM] ++;

		//GT Step4 (CJ has deleted from setR in Step 3.3)
		//每锟斤拷锟斤拷锟斤拷一锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷setR锟斤拷删锟斤拷锟斤拷锟斤拷Step3.3锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟侥猴拷坦锟斤拷锟斤拷锟斤拷setR
		geneO[CJ] ++;
		if (geneO[CJ] < Mnum)
		{
			setR[Rsize] = prior_count + 1;
			Rsize++;
		}
	}

	Max_ET = 0;
	for (int i = 0; i < Jnum; i++)
		if (ET[i * Mnum + Mnum - 1] > Max_ET)
			Max_ET = ET[i * Mnum + Mnum - 1];

	delete[] setR;
	delete[] geneO;

	delete[] ST;
	delete[] ET;

	delete[] M;
	delete[] Mflag;

	return Max_ET;
}
