#pragma once
#include <iostream>
#include <string>
#include <vector>
#include "car.h"
#include "PackingStrategy.h"


using namespace std;

struct cartype;
struct carcapacity;
struct sky_line;
struct sky_line_point;
class distancedata;
class car;
class orderdata;
class ScheduleResult;

class orderdata{
public:
    int accel_start = -1, accel_end = -1, accel_order = -1, accel_input = -1;
    string ordernum;
    string materialPN;
    string start;
    string end;
    int tuonum;
    int taonum;
    int tuo_last_packed = 0;// 表示上次装的托数
    int tuoleft;  //表示当前剩余的托数
    int weight;
    int weight_last_packed = 0;
    int weightleft;
    float weightpertuo;
    float lengthpertuo;
    float package_length;
    float package_width;
    float widthpertuo;
    float area;
    bool carshareflag;
    bool devisionflag;
    bool divided_flag;
    int priority;


public:
    void Initial(cartype type1);
    bool NeedDivision(cartype type1);
    car SelectEmptyCar(vector<cartype> CarTypeVec, vector<car>& CarSequence);  //应该在此处插入order 和 car 吗？
    car SelectEmptyCar(vector<cartype> CarTypeVec, vector<car>& CarSequence, int num, double& total_cost, const vector<distancedata>& DistanceVec = vector<distancedata>());
    void UpdateThisOrder(int sum = 0, double taoTotuo = 0);


    vector<car> SelectOneUsedCar(vector<car>& CarSequence);   //假如可拼车订单一个新车放不下，先开一辆新车，再插空
    vector<car> SelectOneUsedCar(vector<car>& CarSequence, int num);

    car TraverseAllType(vector<car>& CarSequence, vector<cartype> CarTypeVec, int num, double& total_cost, const vector<distancedata>& DistanceVec = vector<distancedata>());
    car TraverseAllType_o(vector<car>& CarSequence, vector<cartype> CarTypeVec, int num, double& total_cost, const vector<distancedata>& DistanceVec = vector<distancedata>());
    car TraverseAllType(vector<cartype> CarTypeVec);
    car FindMinCost(const vector<distancedata>& DistanceVec, vector<car>& AvailableCarSeq, double& total_cost);
};
int CountSameDestUnfinishedOrders(orderdata& target_order, vector<cartype> CarTypeVec,
    vector<string>* pending_reservations = nullptr);
void InitGlobalDistanceMap(const vector<distancedata>& DistanceVec);
double GetDistance(const vector<distancedata>& DistanceVec, string start, string end);
double CalculateRemainingArea(const car & my_car);
ostream& operator<<(ostream& out, tuple<double, double, int> A);