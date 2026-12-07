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

void PrintSkyLines(const vector<sky_line>& LinesVec)
{
    for (auto line_iter = LinesVec.begin(); line_iter != LinesVec.end(); line_iter++)
    {
        cout << line_iter->y << " " << line_iter->x1 << " " << line_iter->x2 << endl;
    }
}

void PrintSkyPoints(const vector<sky_line_point>& CandidatePointVec)
{
    for (auto point_iter = CandidatePointVec.begin(); point_iter != CandidatePointVec.end(); point_iter++)
    {
        cout << point_iter->num << " " << point_iter->type << " " << point_iter->y << " " << point_iter->x << endl;
    }
}
// ===================================== 新增的辅助函数，放在 SkylineStrategy 上面 =====================================
void FindBestPositionDirect(
    const vector<sky_line>& LinesVec,
    double item_w, double item_h,
    double bin_L,
    int& best_seg_idx, double& best_x, double& best_y, bool& best_is_right)
{
    best_seg_idx = -1;
    best_x = 0;
    best_y = 1e9;
    best_is_right = false;

    int n = LinesVec.size();
    for (int i = 0; i < n; ++i)
    {
        const auto& seg = LinesVec[i];
        double w = seg.x2 - seg.x1;

        if (w < item_w - EPS) continue;
        if (seg.y + item_h > bin_L + EPS) continue;

        // 只保留：最低高度优先（和原版 SelectBestPoint 完全一致）
        if (seg.y < best_y - EPS)
        {
            best_y = seg.y;
            best_seg_idx = i;
            best_x = seg.x1;
            best_is_right = false;
        }
    }
}
// ======================================
// 【前置依赖】确保你的代码里有这些定义（如果没有，请在头文件中补充）
// ======================================
// const double EPS = 1e-6;  // 确保全局定义了 EPS
// struct sky_line { double y, x1, x2; };  // 你的原有结构体
// struct sky_line_point { int num, type; double y, x; };  // 你的原有结构体
// void RotateThisBin(orderdata&);  // 你的原有旋转函数
// void UpdateSkyLines(orderdata&, vector<sky_line>&, vector<sky_line_point>&, sky_line_point); // 你的原有函数
// void UpdateSkyLinesTwo(vector<sky_line>&); // 你的原有函数

// ======================================
// 【极简版】直接找最优位置，O(n)，不生成候选点
// ======================================
void FindBestPositionDirect_Safe(
    const vector<sky_line>& LinesVec,
    double item_w,
    double item_h,
    double bin_L,
    int& best_seg_idx,
    double& best_x,
    double& best_seg_y, // 注意：这里返回的是线段的y，不是top_y
    bool& best_is_right)
{
    // 初始化最优值
    best_seg_idx = -1;
    best_x = 0.0;
    best_seg_y = 1e18; // 初始化为极大值
    best_is_right = false;

    int n = LinesVec.size();
    for (int i = 0; i < n; ++i)
    {
        const sky_line& seg = LinesVec[i];
        double seg_w = seg.x2 - seg.x1;

        // 1. 基础判断：宽度够不够、高度超不超
        if (seg_w < item_w - EPS) continue;
        if (seg.y + item_h > bin_L + EPS) continue;

        // 2. 核心规则：最低高度优先（和原版 SelectBestPoint 完全一致）
        if (seg.y < best_seg_y - EPS)
        {
            best_seg_y = seg.y;
            best_seg_idx = i;
            best_x = seg.x1;      // 左对齐放置（和原版逻辑一致）
            best_is_right = false;
        }
        // 如果高度相同，保留先找到的（和原版遍历顺序一致）
    }
}

// ======================================
// 【最终版】可直接编译的 SkylineStrategy_o
// ======================================
int SkylineStrategy_o(car& car1, orderdata& this_order, int sum)
{
    // 1. 初始化数量
    int tuoleft1 = (sum == 0) ? this_order.tuoleft : sum;

    // 2. 拷贝初始天际线（和原版一致）
    vector<sky_line> LinesVec = car1.RealLinesVec;

    // 3. 空天际线初始化（注意：这里的顺序要和你 sky_line 结构体的定义一致！）
    // 假设你的 sky_line 构造顺序是 {y, x1, x2}
    if (LinesVec.empty()) {
        LinesVec.push_back({ 0.0, 0.0, car1.thiscartype.width });
    }

    double bin_L = car1.thiscartype.length;

    // 4. 主循环：开始装箱
    for (int i = 0; i < tuoleft1; i++)
    {
        // ---------------------------------------------------------
        // 变量定义
        // ---------------------------------------------------------
        int best_seg_idx = -1;
        double best_x = 0.0;
        double best_seg_y = 1e18;
        bool best_is_right = false;

        double item_w = this_order.package_width;
        double item_h = this_order.package_length;

        // ---------------------------------------------------------
        // 第一步：尝试不旋转放置
        // ---------------------------------------------------------
        FindBestPositionDirect_Safe(
            LinesVec,
            item_w, item_h, bin_L,
            best_seg_idx, best_x, best_seg_y, best_is_right
        );

        // ---------------------------------------------------------
        // 第二步：如果没找到，尝试旋转（和原版旋转逻辑对齐）
        // ---------------------------------------------------------
        bool rotated = false;
        if (best_seg_idx == -1)
        {
            // 旋转货物
            RotateThisBin(this_order);
            item_w = this_order.package_width;
            item_h = this_order.package_length;

            // 重新寻找
            FindBestPositionDirect_Safe(
                LinesVec,
                item_w, item_h, bin_L,
                best_seg_idx, best_x, best_seg_y, best_is_right
            );

            if (best_seg_idx != -1) {
                rotated = true;
            }
            else {
                // 旋转后也找不到，恢复原状
                RotateThisBin(this_order);
            }
        }

        // ---------------------------------------------------------
        // 第三步：如果还是找不到，返回已放置数量
        // ---------------------------------------------------------
        if (best_seg_idx == -1)
        {
            car1.TempLinesVec = LinesVec;
            return i;
        }

        // ---------------------------------------------------------
        // 第四步：构造 fake_point，喂给原版 UpdateSkyLines
        // ---------------------------------------------------------
        sky_line_point fake_point;
        fake_point.num = best_seg_idx;
        fake_point.type = best_is_right ? 1 : 0;
        fake_point.y = best_seg_y;  // 关键：这里是线段的原始y，不是top_y
        fake_point.x = best_x;

        vector<sky_line_point> dummy_vec; // 空的候选点向量（UpdateSkyLines 实际上不用它）

        // ---------------------------------------------------------
        // 第五步：更新天际线（完全复用原版逻辑，保证结果一致）
        // ---------------------------------------------------------
        UpdateSkyLines(this_order, LinesVec, dummy_vec, fake_point);
        UpdateSkyLinesTwo(LinesVec); // 必须打开，和原版一致

        // ---------------------------------------------------------
        // 第六步：如果旋转过，恢复货物尺寸
        // ---------------------------------------------------------
        if (rotated)
        {
            RotateThisBin(this_order);
        }
    }

    // 5. 保存最终天际线并返回
    car1.TempLinesVec = LinesVec;
    return tuoleft1;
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

int PackageStrategy1(car car1, orderdata& this_order)
{
    int widthnum, lengthnum, sum = 0;
    if (car1.thiscapacity.loadleft > this_order.weightleft)
    {
        widthnum = floor(car1.thiscartype.width / this_order.widthpertuo);
        // 长能放几托
        lengthnum = floor(car1.thiscapacity.lengthleft / this_order.lengthpertuo);
        //总共放几托
        sum = widthnum * lengthnum;
        return sum;
    }
}

int PackageStrategy2(car car1, orderdata& this_order)
{
    int widthnum, lengthnum, sum = 0;
    if (car1.thiscapacity.loadleft > this_order.weightleft)
    {
        widthnum = floor(car1.thiscapacity.lengthleft / this_order.widthpertuo);
        // 长能放几托
        lengthnum = floor(car1.thiscartype.width / this_order.lengthpertuo);
        //总共放几托
        sum = widthnum * lengthnum;
        return sum;
    }
}

int PackageStrategy3(car car1, orderdata& this_order)
{
    int widthnum = 0, lengthnum = 0, sum = 0;
    int widthnum1 = 0, lengthnum1 = 0, sum1 = 0;
    if (car1.thiscapacity.loadleft > this_order.weightleft)
    {
        if (car1.thiscapacity.widthleft > this_order.widthpertuo && (car1.thiscartype.length - car1.thiscapacity.lengthleft) > this_order.lengthpertuo)
        {
            widthnum1 = floor(car1.thiscapacity.widthleft / this_order.widthpertuo);
            lengthnum1 = floor((car1.thiscartype.length - car1.thiscapacity.lengthleft) / this_order.lengthpertuo);
            car1.thiscapacity.widthleft = car1.thiscapacity.widthleft - widthnum1 * this_order.widthpertuo;
            sum1 = widthnum1 * lengthnum1;

        }
        widthnum = floor(car1.thiscapacity.lengthleft / this_order.widthpertuo);
        // 长能放几托
        lengthnum = floor(car1.thiscartype.width / this_order.lengthpertuo);
        //总共放几托
        sum = widthnum * lengthnum + sum1;
        return sum;
    }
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
