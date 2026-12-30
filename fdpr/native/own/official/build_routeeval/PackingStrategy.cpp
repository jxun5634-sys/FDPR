#include "PackingStrategy.h"
#include <cmath>
#include <cmath>

bool sky_line::operator < (const sky_line& b)
{
    return this->y < b.y;
}

bool IsYSmaller(const sky_line& a, const sky_line& b) {
    return a.y < b.y;  //按高度排序
}

bool IsYBigger(const sky_line& a, const sky_line& b) {
    return a.y > b.y;  //按高度排序
}

bool IsX1Smaller(const sky_line& a, const sky_line& b) {
    return a.x1 < b.x1;  //按x排序
}

void GetCandidatePoint(const vector<sky_line>& LinesVec, vector<sky_line_point>& CandidatePointVec)
{
    int count = 0;
    CandidatePointVec.clear();
    if (LinesVec.size() == 1)
    {
        sky_line_point point1{ count, 0, LinesVec[0].y, LinesVec[0].x1 };
        sky_line_point point2{ count, 1, LinesVec[0].y, LinesVec[0].x2 };
        CandidatePointVec.push_back(point1);
        CandidatePointVec.push_back(point2);
    }
    else
    {
        for (auto line_iter = LinesVec.begin(); line_iter != LinesVec.end(); line_iter++)
        {
            if (line_iter == LinesVec.begin())
            {
                sky_line_point point1{ count, 0, line_iter->y, line_iter->x1 };
                CandidatePointVec.push_back(point1);

                if (IsYSmaller(*line_iter, *(line_iter + 1)))
                {
                    sky_line_point point1{ count, 1, line_iter->y, line_iter->x2 };
                    CandidatePointVec.push_back(point1);
                }
            }
            else if (line_iter == LinesVec.end() - 1)
            {
                if (IsYSmaller(*line_iter, *(line_iter - 1)))
                {
                    sky_line_point point1{ count, 0, line_iter->y, line_iter->x1 };
                    CandidatePointVec.push_back(point1);
                }
                sky_line_point point1{ count, 1, line_iter->y, line_iter->x2 };
                CandidatePointVec.push_back(point1);
            }
            else
            {
                if (IsYSmaller(*line_iter, *(line_iter - 1)))
                {
                    sky_line_point point1{ count, 0, line_iter->y, line_iter->x1 };
                    CandidatePointVec.push_back(point1);
                }

                if (IsYSmaller(*line_iter, *(line_iter + 1)))
                {
                    sky_line_point point1{ count, 1, line_iter->y, line_iter->x2 };
                    CandidatePointVec.push_back(point1);
                }
            }
            count++;
        }
    }
}

void GetAvailablePoint(orderdata& this_order, car car1, const vector<sky_line>& LinesVec, const vector<sky_line_point>& CandidatePointVec, vector<sky_line_point>& AvailablePointVec)
{
    AvailablePointVec.clear();

    // A skyline point may start a placement only across a contiguous span
    // whose every segment is no higher than the placement baseline.  The
    // previous candidate-point walk could skip a higher segment and therefore
    // admit a rectangle that overlaps an already packed pallet.
    for (const auto& point : CandidatePointVec)
    {
        if (point.num < 0 || point.num >= static_cast<int>(LinesVec.size()) ||
            this_order.package_length + point.y >
                car1.thiscartype.length + EPS)
        {
            continue;
        }

        double available_width = 0.0;
        if (point.type == 0)  // left endpoint: scan to the right
        {
            for (int index = point.num;
                 index < static_cast<int>(LinesVec.size()); ++index)
            {
                const auto& line = LinesVec[static_cast<size_t>(index)];
                if (line.y > point.y + EPS)
                {
                    break;
                }
                available_width += line.x2 - line.x1;
                if (available_width + EPS >= this_order.package_width)
                {
                    AvailablePointVec.push_back(point);
                    break;
                }
            }
        }
        else  // right endpoint: scan to the left
        {
            for (int index = point.num; index >= 0; --index)
            {
                const auto& line = LinesVec[static_cast<size_t>(index)];
                if (line.y > point.y + EPS)
                {
                    break;
                }
                available_width += line.x2 - line.x1;
                if (available_width + EPS >= this_order.package_width)
                {
                    AvailablePointVec.push_back(point);
                    break;
                }
            }
        }
    }
}

sky_line_point SelectBestPoint(const vector<sky_line_point>& AvailablePointVec)
{
    //sort(AvailablePointVec.begin(), AvailablePointVec.end(),
    sky_line_point best_point;
    if (AvailablePointVec.size())
    {
        best_point = *AvailablePointVec.begin();
        for (auto point_iter = AvailablePointVec.begin(); point_iter != AvailablePointVec.end(); point_iter++)
        {
            if (point_iter->y + EPS < best_point.y)
            {
                best_point = *point_iter;
            }
        }
    }
    else
    {
        best_point = { -1,-1,-1,-1 }; // 无效点
    }


    return best_point;
}

void UpdateSkyLines(orderdata& this_order, vector<sky_line>& LinesVec, vector<sky_line_point>& CandidatePointVec, sky_line_point point)  // 输入参数为旧的天际线序列和货物所装的点，生成新的天际线序列和候选点
{
    if (!point.type) //如果是一个左端点
    {
        sky_line this_line = LinesVec[point.num];
        if ((this_order.package_width + EPS) < (this_line.x2 - this_line.x1))  //当前线段能放下该货物且有剩余
        {
            sky_line line_new{ this_line.y + this_order.package_length , this_line.x1, this_line.x1 + this_order.package_width };
            LinesVec[point.num].x1 = this_line.x1 + this_order.package_width;
            LinesVec.insert(LinesVec.begin() + point.num, line_new);
        }
        else if (this_order.package_width > (this_line.x2 - this_line.x1 + EPS))  //当前线段不能放下该货物
        {
            LinesVec[point.num].x2 = this_line.x1 + this_order.package_width;
            LinesVec[point.num].y = this_line.y + this_order.package_length;
            for (int i = point.num + 1; i < LinesVec.size(); i++)
            {
                if (LinesVec[point.num].x2 > (LinesVec[i].x2 + EPS))
                {
                    LinesVec[i].y = -1;
                }
                else if ((LinesVec[point.num].x2 + EPS) < (LinesVec[i].x2))
                {
                    LinesVec[i].x1 = LinesVec[point.num].x2;
                    break;
                }
                else
                {
                    LinesVec[i].y = -1;
                    break;
                }
            }
        }
        else    //当前线段刚好能放下该货物
        {
            LinesVec[point.num].y = this_line.y + this_order.package_length;
        }
    }
    else // 是一个右端点
    {
        sky_line this_line = LinesVec[point.num];
        if ((this_order.package_width + EPS) < (this_line.x2 - this_line.x1))  //当前线段能放下该货物且有剩余
        {
            sky_line line_new{ this_line.y + this_order.package_length , this_line.x2 - this_order.package_width, this_line.x2 };
            LinesVec[point.num].x2 = this_line.x2 - this_order.package_width;
            LinesVec.insert(LinesVec.begin() + point.num + 1, line_new);
        }
        else if (this_order.package_width > (this_line.x2 - this_line.x1 + EPS))  //当前线段不能放下该货物
        {
            LinesVec[point.num].x1 = this_line.x2 - this_order.package_width;
            LinesVec[point.num].y = this_line.y + this_order.package_length;
            for (int i = point.num - 1; i >= 0; i--)
            {
                if ((LinesVec[point.num].x1 + EPS) < LinesVec[i].x1)
                {
                    LinesVec[i].y = -1;
                }
                else if (LinesVec[point.num].x1 > (LinesVec[i].x1 + EPS))
                {
                    LinesVec[i].x2 = LinesVec[point.num].x1;
                    break;
                }
                else
                {
                    LinesVec[i].y = -1;
                    break;
                }
            }
        }
        else  // 当前线段刚好能放下该货物
        {
            LinesVec[point.num].y = this_line.y + this_order.package_length;
        }
    }
    GetUpdatedLines(LinesVec);
}

void UpdateSkyLinesTwo(vector<sky_line>& LinesVec)  // 合并无法放下货物的凹区域，目前只检测一次，若合并后还有无法放下货物的凹区域，待改进
{
    double package_width_min = 0.2;

    if (LinesVec.size() > 1)
    {
        for (auto line_iter = LinesVec.begin(); line_iter != LinesVec.end(); line_iter++)
        {
            if (line_iter == LinesVec.begin())
            {
                if (line_iter->y + EPS < (line_iter + 1)->y && (line_iter->x2 - line_iter->x1 + EPS) < package_width_min)
                {
                    line_iter->y = (line_iter + 1)->y;
                }
            }
            else if (line_iter == LinesVec.end() - 1)
            {
                if (line_iter->y + EPS < (line_iter - 1)->y && (line_iter->x2 - line_iter->x1 + EPS) < package_width_min)
                {
                    line_iter->y = (line_iter - 1)->y;
                }
            }
            else
            {
                if (line_iter->y + EPS < (line_iter - 1)->y && line_iter->y + EPS < (line_iter + 1)->y && (line_iter->x2 - line_iter->x1 + EPS) < package_width_min)
                {
                    line_iter->y = min((line_iter - 1)->y, (line_iter + 1)->y);
                }
            }

        }
        GetUpdatedLines(LinesVec);
    }

}

void RotateThisBin(orderdata& this_order)
{
    float tmp;
    tmp = this_order.package_width;
    this_order.package_width = this_order.package_length;
    this_order.package_length = tmp;
}

void GetUpdatedLines(vector<sky_line>& LinesVec)
{
    vector<sky_line> LinesVecNew;
    for (auto line_iter = LinesVec.begin(); line_iter != LinesVec.end() - 1; line_iter++)   // 合并高度相同的相邻天际线
    {
        for (auto line_iter1 = line_iter + 1; line_iter1 != LinesVec.end(); line_iter1++)
        {
            if (fabs(line_iter1->y - line_iter->y) < EPS)
            {
                line_iter->x2 = line_iter1->x2;
                line_iter1->y = -1;
            }
            else
            {
                break;
            }
        }
    }


    for (auto line_iter = LinesVec.begin(); line_iter != LinesVec.end(); line_iter++)
    {
        if (fabs(line_iter->y + 1) < EPS)
            continue;
        else
        {
            LinesVecNew.push_back(*line_iter);
        }
    }
    LinesVec = LinesVecNew;
}

int SkylineStrategy(car& car1, orderdata& this_order, int sum)
{
    int tuoleft1;
    if (!sum)
    {
        tuoleft1 = this_order.tuoleft;
    }
    else
    {
        tuoleft1 = sum;
    }


    vector<sky_line> LinesVec = car1.RealLinesVec;
    vector<sky_line_point> CandidatePointVec;
    vector<sky_line_point> AvailablePointVec;

    for (int i = 0; i < tuoleft1; i++)
    {
        GetCandidatePoint(LinesVec, CandidatePointVec);    //生成候选点集合
        GetAvailablePoint(this_order, car1, LinesVec, CandidatePointVec, AvailablePointVec);
        sky_line_point point = SelectBestPoint(AvailablePointVec);
        if (point.num == -1)
        {
            RotateThisBin(this_order);
            GetCandidatePoint(LinesVec, CandidatePointVec);
            GetAvailablePoint(this_order, car1, LinesVec, CandidatePointVec, AvailablePointVec);
            sky_line_point point2 = SelectBestPoint(AvailablePointVec);
            if (point2.num == -1)
            {
                car1.TempLinesVec = LinesVec;
                RotateThisBin(this_order);
                return i;
            }
            else
            {
                UpdateSkyLines(this_order, LinesVec, CandidatePointVec, point2);
                UpdateSkyLinesTwo(LinesVec);
                RotateThisBin(this_order);
            }
        }
        else
        {
            UpdateSkyLines(this_order, LinesVec, CandidatePointVec, point);
            UpdateSkyLinesTwo(LinesVec);
        }

    }

    car1.TempLinesVec = LinesVec;
    return  tuoleft1;
}

int PackageStrategy1(cartype car_type, orderdata& this_order)
{
    int widthnum, lengthnum, sum;
    //宽能放几托
    widthnum = floor(car_type.width / this_order.widthpertuo);
    // 长能放几托
    lengthnum = floor(car_type.length / this_order.lengthpertuo);
    //总共放几托
    sum = widthnum * lengthnum;

    return sum;
}

int PackageStrategy2(cartype car_type, orderdata& this_order)
{
    int widthnum, lengthnum, sum;
    //宽能放几托
    widthnum = floor(car_type.length / this_order.widthpertuo);
    // 长能放几托
    lengthnum = floor(car_type.width / this_order.lengthpertuo);
    //总共放几托
    sum = widthnum * lengthnum;

    return sum;
}

int* PackageStrategySelect(cartype car_type, orderdata& this_order)
{
    // The caller consumes this immediately.  The old stack array was returned
    // by pointer, leaving a dangling pointer and making identical evaluations
    // produce different vehicle choices and costs.
    static thread_local int StrategyResult[2];
    vector<int> result_sum;

    int sum1 = PackageStrategy1(car_type, this_order);
    result_sum.push_back(sum1);

    int sum2 = PackageStrategy2(car_type, this_order);
    result_sum.push_back(sum2);


    //寻找最大值和位置
    int sum = *max_element(result_sum.begin(), result_sum.end());
    int strategy_num = max_element(result_sum.begin(), result_sum.end()) - result_sum.begin() + 1;

    // 存储结果
    StrategyResult[0] = sum;
    StrategyResult[1] = strategy_num;

    return StrategyResult;
}
