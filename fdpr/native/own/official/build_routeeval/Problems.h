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

inline void ResetTimeStatistics();
inline void PrintTimeStatistics();
