#include <iostream>
#include <algorithm>
#include <vector>
#include <string>
#include <numeric>
#include <limits>
#include <set>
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
int g_dynamic_open_actions = 0;
int g_dynamic_candidates = 0;
int g_dynamic_weight_rejects = 0;
int g_dynamic_order_limit_rejects = 0;
int g_max_orders_per_vehicle = 4;
int g_dynamic_skyline_checks = 0;
std::vector<orderdata> g_unfinishedOrders;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
std::unordered_set<std::string> g_premergeReservedOrders;
#endif

bool comp(const orderdata& a, const orderdata& b) {
	return a.priority < b.priority;
}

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

bool RepackExistingRoute(
	const car& source,
	const cartype& target,
	car& repacked)
{
	repacked = car(target);
	for (const auto& stored : source.orderseq) {
		orderdata fragment = stored;
		const int quantity = StoredQuantity(fragment);
		const double weight = StoredWeight(fragment, quantity);
		if (quantity <= 0 ||
			repacked.thiscapacity.loadleft + 1e-5 < weight) {
			++g_dynamic_weight_rejects;
			return false;
		}
		++g_dynamic_skyline_checks;
		const int packed = SkylineStrategy(repacked, fragment, quantity);
		if (packed < quantity) return false;
		fragment.tuo_last_packed = quantity;
		fragment.weight_last_packed = static_cast<float>(weight);
		repacked.UpdateCapacity(fragment, false);
	}
	repacked.stop_times = source.stop_times;
	repacked.FullFlag = OrderCapReached(source.orderseq.size());
	return true;
}

bool AppendFragment(
	const car& base,
	const orderdata& source_order,
	int quantity,
	car& result)
{
	if (OrderCapReached(base.orderseq.size())) {
		++g_dynamic_order_limit_rejects;
		return false;
	}

	orderdata fragment = source_order;
	const double weight = quantity * source_order.weightpertuo;
	if (base.thiscapacity.loadleft + 1e-5 < weight) {
		++g_dynamic_weight_rejects;
		return false;
	}

	result = base;
	++g_dynamic_skyline_checks;
	const int packed = SkylineStrategy(result, fragment, quantity);
	if (packed < quantity) return false;

	fragment.tuo_last_packed = quantity;
	fragment.weight_last_packed = static_cast<float>(weight);
	result.UpdateCapacity(fragment, false);
	result.FullFlag = OrderCapReached(result.orderseq.size());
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

DynamicVehicleAction SelectDynamicVehicleAction(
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
			for (const auto& target : CarTypeVec) {
				// Keep the current type or upgrade. Final skyline downsizing
				// remains responsible for later downgrades.
				if (target.maxload + 1e-5 < route.thiscartype.maxload) continue;

				car base;
				const bool same_type = SameVehicleType(target, route.thiscartype);
				if (same_type) {
					base = route;
				}
				else if (!RepackExistingRoute(route, target, base)) {
					continue;
				}

				car result;
				if (!AppendFragment(base, order, quantity, result)) continue;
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
		car result;
		if (!AppendFragment(empty, order, quantity, result)) continue;
		ConsiderDynamicAction(
			DynamicVehicleActionKind::OpenNew,
			std::numeric_limits<size_t>::max(),
			DynamicRouteCost(result, DistanceVec),
			std::move(result),
			best);
	}

	return best;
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
	InitUnfinishedOrders(ShareOrderVec);

	// 锟斤拷锟矫讹拷锟斤拷锟斤拷锟饺硷拷锟斤拷锟斤拷锟斤拷
	for (int i = 0; i < nn; i++)
	{
		ShareOrderVec[i].priority = var[i];
	}
	sort(ShareOrderVec.begin(), ShareOrderVec.end(), comp);

	// ========== 原锟斤拷锟斤拷锟斤拷锟斤拷锟竭硷拷锟斤拷锟斤拷全锟斤拷锟斤拷锟斤拷锟斤拷锟睫改ｏ拷 ==========
	g_dynamic_reuse_actions = 0;
	g_dynamic_retype_actions = 0;
	g_dynamic_open_actions = 0;
	g_dynamic_candidates = 0;
	g_dynamic_weight_rejects = 0;
	g_dynamic_order_limit_rejects = 0;
	g_dynamic_skyline_checks = 0;

	for (auto iter = ShareOrderVec.begin(); iter != ShareOrderVec.end(); ++iter)
	{
		while (iter->tuoleft > 0) {
			const int quantity = DynamicFragmentQuantity(*iter, CarTypeVec);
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

			RecordSelectedAction(action.kind);
			total_cost += action.delta_cost;
			if (action.kind == DynamicVehicleActionKind::OpenNew) {
				CarSequence.push_back(action.resulting_route);
			}
			else {
				CarSequence[action.route_index] = action.resulting_route;
			}

			iter->tuo_last_packed = quantity;
			iter->weight_last_packed =
				static_cast<float>(quantity * iter->weightpertuo);
			iter->tuoleft -= quantity;
			iter->weightleft = static_cast<int>(
				std::max(0.0f, iter->tuoleft * iter->weightpertuo));
			iter->divided_flag = iter->tuoleft > 0 || iter->devisionflag;

			this_order = iter->ordernum;
			mapOrdernumToCar[this_order] = action.resulting_route;
		}
		RemoveProcessedOrder(*iter);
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
	AdjustCarSequence(CarSequence, CarTypeVec);
#ifdef FINAL_SKYLINE_DOWNSIZE
	// Rebuild every final route cost from the final vehicle type and the same
	// nearest-neighbour visit rule used by FindMinCost. Incremental order_cost
	// entries can be incomplete for the first fragment of a split order.
	total_cost = 0.0;
	for (auto& route : CarSequence) {
		vector<orderdata> unvisited = route.orderseq;
		string current_position = unvisited.empty() ? string() : unvisited.front().start;
		unordered_set<string> charged_orders;
		route.order_cost.clear();
		while (!unvisited.empty()) {
			double best_distance = 1e9;
			size_t best_index = unvisited.size();
			for (size_t i = 0; i < unvisited.size(); ++i) {
				const double distance =
					GetDistance(current_position, unvisited[i].end, DistanceVec);
				if (distance < best_distance) {
					best_distance = distance;
					best_index = i;
				}
			}
			if (best_index == unvisited.size()) {
				throw std::runtime_error("missing distance while rebuilding final route cost: " + current_position + " -> " + unvisited.front().end);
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
		total_cost += accumulate(route.order_cost.begin(), route.order_cost.end(), 0.0);
	}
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
