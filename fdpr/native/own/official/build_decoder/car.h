#pragma once
#include <fstream>
#include <string>
#include <vector>
#include <map>
#include <array>
#include "OrderData.h"

using namespace std;

struct cartype;
struct carcapacity;
struct sky_line;
struct sky_line_point;
class distancedata;
class car;
class orderdata;
class ScheduleResult;

struct cartype {
    float type;
    float length; //单位 米
    float width; // 单位 米
    float maxload; // 单位 kg
    float cost;  //单位 米/公里
};

struct carcapacity {

    float lengthleft;
    float widthleft;
    float loadleft;
    float arealeft;

};



class distancedata {
public:
    string start;
    string end;
    float distance;
};//距离数据行的类定义

class car {
public:

    mutable std::array<int,5> accel_geometry_key{};
    mutable unsigned accel_geometry_version=0;
    mutable double accel_geometry_distance=0.0;
    cartype thiscartype;
    carcapacity thiscapacity;
    vector<orderdata> orderseq;
    vector<sky_line> RealLinesVec;
    vector<sky_line> TempLinesVec;
    vector<tuple<double, double, int>> CarriedPackagesVec; //存储当前车辆所装包裹的尺寸
    vector<double> order_cost;
    bool FullFlag = 0;
    int stop_times = 0;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
    vector<string> pending_premerge_reservations;
#endif

public:
    car();
    car(cartype cartype1);
    bool operator == (const car& b);
    void UpdateCapacity(orderdata order1, bool car_exit, car secondcar = car());
    void UpdateCapacity(orderdata order1, int Strategynum);
    void UpdateCapacity(orderdata order1);
    // bool IsThisCarAvailable(orderdata& thisorder);

};

void AdjustCarSequence(vector<car>& CarSequence, vector<cartype> CarTypeVec);
#ifdef FINAL_SKYLINE_DOWNSIZE
extern int g_last_downgraded_routes;
extern int g_last_downsize_weight_rejects;
extern int g_last_downsize_area_rejects;
extern int g_last_downsize_skyline_checks;
#endif