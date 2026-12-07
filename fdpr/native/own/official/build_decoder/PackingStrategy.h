#pragma once
#include <string>
#include <vector>
#include <map>
#include <algorithm>
#include "OrderData.h"
#include "car.h"

#define EPS 1e-6
#define min_length 0.1

using namespace std;

struct cartype;
struct carcapacity;
struct sky_line;
struct sky_line_point;
class distancedata;
class car;
class orderdata;
class ScheduleResult;

typedef int (UsedStrategy)(cartype car_type, orderdata& order);
typedef int (EmptyStrategy)(car& car, orderdata& order);

struct sky_line {
    //int j = 0;
    double y = 0;
    double x1 = 0;
    double x2 = 0;

    bool operator < (const sky_line& b);
};

struct sky_line_point {
    int num = 0;  //所属的line数？ 有用吗
    int type = 0; //0代表它是一个左端点，1代表它是一个右端点
    double y = 0;
    double x = 0;
};

bool IsYSmaller(const sky_line& a, const sky_line& b);

bool IsYBigger(const sky_line& a, const sky_line& b);

bool IsX1Smaller(const sky_line& a, const sky_line& b);

void GetCandidatePoint(const vector<sky_line>& LinesVec, vector<sky_line_point>& CandidatePointVec);

void GetAvailablePoint(orderdata& this_order, car car1, const vector<sky_line>& LinesVec, const vector<sky_line_point>& CandidatePointVec, vector<sky_line_point>& AvailablePointVec);
    
sky_line_point SelectBestPoint(const vector<sky_line_point>& AvailablePointVec);
    
void UpdateSkyLines(orderdata& this_order, vector<sky_line>& LinesVec, vector<sky_line_point>& CandidatePointVec, sky_line_point point);
    
void UpdateSkyLinesTwo(vector<sky_line>& LinesVec);
    
void RotateThisBin(orderdata& this_order);

void GetUpdatedLines(vector<sky_line>& LinesVec);

void PrintSkyLines(const vector<sky_line>& LinesVec);

void PrintSkyPoints(const vector<sky_line_point>& CandidatePointVec);

int SkylineStrategy(car& car1, orderdata& this_order, int sum = 0);


int PackageStrategy1(cartype car_type, orderdata& this_order);  // 针对空车
int PackageStrategy2(cartype car_type, orderdata& this_order);  // 针对空车
int PackageStrategy3(cartype car_type, orderdata& this_order);

int PackageStrategy1(car car1, orderdata& this_order);   // 针对已使用车的重载
int PackageStrategy2(car car1, orderdata& this_order);   // 针对已使用车的重载
int PackageStrategy3(car car1, orderdata& this_order);   // 针对已使用车的重载


int* PackageStrategySelect(cartype car_type, orderdata& this_order);
