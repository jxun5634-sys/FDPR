#pragma once
#include <math.h>
#include <time.h>
#include <random>
#include<vector>
#include <unordered_set>
#include "car.h"
#include "OrderData.h"
using namespace std;
//extern double MAX_SAME_DEST ;
//extern double MAX_SAME_DEST_NEW ;
//extern double rate;
// GlobalVars.h
extern double min_cost;
extern std::vector<orderdata> g_unfinishedOrders;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
extern std::unordered_set<std::string> g_premergeReservedOrders;
#endif
extern std::vector<double> mean_cost;
extern double select_1;
extern double select_2;
extern double select_3;
extern double select_4;
extern double rate_new;
extern int Gen_now;
extern int count1;
extern int count2;
extern int count3;
extern int g_dynamic_reuse_actions;
extern int g_dynamic_retype_actions;
extern int g_dynamic_open_actions;
extern int g_dynamic_candidates;
extern int g_dynamic_weight_rejects;
extern int g_dynamic_order_limit_rejects;
// Per-vehicle order cap (0 = no cap; packing/weight limits only).
extern int g_max_orders_per_vehicle;

inline bool OrderCapJustReached(size_t n) {
    return g_max_orders_per_vehicle > 0
        && n == static_cast<size_t>(g_max_orders_per_vehicle);
}
inline bool OrderCapReached(size_t n) {
    return g_max_orders_per_vehicle > 0
        && n >= static_cast<size_t>(g_max_orders_per_vehicle);
}
inline bool OrderCapExceeded(size_t n) {
    return g_max_orders_per_vehicle > 0
        && n > static_cast<size_t>(g_max_orders_per_vehicle);
}
inline bool OrderCapFree(size_t n) {
    return g_max_orders_per_vehicle <= 0
        || n < static_cast<size_t>(g_max_orders_per_vehicle);
}
extern int g_dynamic_skyline_checks;
extern int g_dynamic_capacity_rejects;
extern int g_dynamic_aggregate_route_rejects;
extern int g_dynamic_cost_prunes;
extern int g_dynamic_cost_pruning_enabled;
extern int g_dynamic_beam_width;
extern int g_dynamic_beam_actions_per_state;
extern int g_dynamic_beam_states_expanded;
extern int g_dynamic_beam_peak_states;
extern int g_joint_pack_mode;
// Pure global-pallet Skyline acceleration level:
// 0 baseline; 1 local range scan + linear skyline update;
// 2 level 1 + provably equivalent zero-height early exit;
// 3 level 2 + exact-input heuristic-result memoization;
// 4 untouched baseline kernel + exact-input heuristic-result memoization.
extern int g_joint_skyline_optimization;
extern long long g_joint_route_calls;
extern long long g_joint_route_successes;
extern long long g_joint_route_failures;
extern long long g_joint_primary_calls;
extern long long g_joint_primary_successes;
extern long long g_joint_primary_failures;
extern long long g_joint_block_orders_tested;
extern long long g_joint_pallet_calls;
extern long long g_joint_pallet_successes;
extern long long g_joint_pallet_failures;
extern long long g_joint_pallet_layout_attempts;
extern long long g_joint_skyline_cache_hits;
extern long long g_joint_skyline_cache_misses;
extern long long g_joint_primary_time_ns;
extern long long g_joint_pallet_time_ns;
#define PI 3.1415926

double randnorm(double miu, double score);
void heap_adjust(int* num, int s, int len);
void heap_sort(int* num, int len);
void heap_sort_double(double* num1, int* num2, int len);
void heap_adjust_double(double* num1, int* num2, int s, int len);

void heap_adjust(int* num1, int* num2, int s, int len);
void heap_sort(int* num1, int* num2, int len);

double JSP2(double** Tdata, int* var, int jnum, int mnum);
double JSP3(double** Tdata, int* var, int jnum, int mnum);
double JSP4(double** Tdata, int* var, int Jnum, int Mnum);

double JSP5(double** Tdata, int* var, int Jnum, int Mnum);
double JSP6(double** Tdata, int* var, int Jnum, int Mnum);

bool comp(const orderdata& a, const orderdata& b);
double PocEval(int* var, int nn, vector<car>& CarSequence, vector<distancedata>& DistanceVec, vector<orderdata> ShareOrderVec, const vector<cartype>& CarTypeVec, map<string, car>& mapOrdernumToCar);
double PocEvalFastInput(int* var, int nn, vector<car>& CarSequence, vector<distancedata>& DistanceVec, const vector<orderdata>& source_orders, const vector<cartype>& CarTypeVec, map<string, car>& mapOrdernumToCar);

inline void ResetTimeStatistics();
inline void PrintTimeStatistics();
