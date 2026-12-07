#include "OrderData.h"
#include <unordered_map>   // ������ϣ��ͷ�ļ�
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include"Problems.h"
#include <vector>
#include <string>
#include <limits>
#include <utility>
#include <unordered_set>
#include <climits>
#include <climits>
// ========== ���������ͷּ����壨����̶�25����ֵ�� ==========
// ���͵ȼ�ö�٣������طּ������Զ�����ֵ��
enum CarGrade {
    GRADE_SMALL = 0,    // С�ͳ���< 10��
    GRADE_MEDIUM = 1,   // ���ͳ���10~20��
    GRADE_LARGE = 2,    // ���ͳ���20~25��
    GRADE_XLARGE = 3,   // �ش��ͳ�����25��
    GRADE_UNKNOWN = 4   // δ֪�ȼ�
};

// ���ͷּ��жϺ���������������ֵ��
CarGrade GetCarGrade(int maxload) {
    if (maxload < 10000) {          // <10�֣�С��
        return GRADE_SMALL;
    }
    else if (maxload < 15000) {   // 10~15�֣�����
        return GRADE_MEDIUM;
    }
    else if (maxload < 25000) {   // 15~25�֣�����
        return GRADE_LARGE;
    }
    else if (maxload >= 25000) {  // ��25�֣��ش���
        return GRADE_XLARGE;
    }
    else {
        return GRADE_UNKNOWN;
    }
}

// �ּ��������ã�ÿ���ȼ������ۿ�/���ʣ����ԭ�̶�ֵ��
struct GradeParam {
    double base_discount;  // �����ۿ�
    double max_discount;   // ����ۿ�
    double prob_base;      // ��������
    double prob_max;       // ������
};

// ��ȡ��Ӧ�ȼ��Ĳ�������ֱ���޸Ĵ˴����ã������ҵ���߼���
GradeParam GetGradeParam(CarGrade grade) {
    switch (grade) {
    case GRADE_SMALL:
        return { select_1, select_1, 0.0, 0.0 };  // С�ͳ������ۿۡ��͸���
    case GRADE_MEDIUM:
        return { select_2, select_2, 0.0, 0.0 };  // ���ͳ������ۿۡ��и���
    case GRADE_LARGE:
        return { select_3, select_3, 0.0, 0.0 };  // ���ͳ������ۿۡ��߸���
    case GRADE_XLARGE:
        return { select_4, select_4, 0.0, 0.0 };  // �ش��ͳ�������ۿۡ���߸���
    default:
        return { 1.0, 0.6, 0.1, 0.7 };  // δ֪�ȼ�������ԭ����
    }
}
// ===================== ȫ�ֹ�ϣ����������һ�Σ� =====================
struct DistanceKey {
    std::string start;
    std::string end;
    bool operator==(const DistanceKey& other) const {
        return start == other.start && end == other.end;
    }
};

namespace std {
    template<> struct hash<DistanceKey> {
        size_t operator()(const DistanceKey& key) const {
            // �򻯹�ϣ���������ͼ��㿪��
            return hash<string>()(key.start + "|" + key.end);
        }
    };
}

// ȫ�־�̬��ϣ��������ʼ��1�Σ�
static std::unordered_map<DistanceKey, float> g_distanceMap;
// ��ǹ�ϣ���Ƿ��ѳ�ʼ��
static bool g_isMapInited = false;
// ��ʼ����ϣ�������״ε�����Ч��
void InitGlobalDistanceMap(const std::vector<distancedata>& DistanceVec) {
    if (!g_isMapInited && !DistanceVec.empty()) {
        for (const auto& dis : DistanceVec) {
            DistanceKey key = { dis.start, dis.end };
            g_distanceMap[key] = dis.distance;
            // Distance CSVs store an undirected city pair only once. Populate
            // the reverse key so every route lookup has a defined value.
            DistanceKey reverse_key = { dis.end, dis.start };
            if (g_distanceMap.find(reverse_key) == g_distanceMap.end()) {
                g_distanceMap[reverse_key] = dis.distance;
            }
        }
        g_isMapInited = true; // ����ѳ�ʼ������������ִ��
    }
}
// ===================== ԭ������ȫ���������޸� FindMinCost �� GetDistance =====================
void orderdata::Initial(cartype type1)
{
    this->tuoleft = this->tuonum;
    this->weightleft = this->weight;
    this->divided_flag = 0;
    package_width = lengthpertuo;
    package_length = widthpertuo;
    NeedDivision(type1);
}

bool orderdata::NeedDivision(cartype type1)
{
    // Industrial inputs are already fixed sub-orders. Never divide an input row.
    if (const char* fixed = std::getenv("FDPR_FIXED_SUBORDERS");
        fixed != nullptr && fixed[0] == '1') {
        devisionflag = false;
        return false;
    }
    if (weight > type1.maxload) {
        devisionflag = true;
        return true;
    }

    // Two closed-form grid orientations are cheap certificates. If neither
    // succeeds, make one constructive skyline attempt on the largest vehicle
    // before declaring that the order must be split.
    const int grid_1 = PackageStrategy1(type1, *this);
    const int grid_2 = PackageStrategy2(type1, *this);
    if (std::max(grid_1, grid_2) >= tuonum) {
        devisionflag = false;
        return false;
    }

    car largest(type1);
    orderdata copy = *this;
    const int skyline_packed = SkylineStrategy(largest, copy, tuonum);
    devisionflag = skyline_packed < tuonum;
    return devisionflag;
}

void orderdata::UpdateThisOrder(int sum, double taoTotuo)
{
    if (!divided_flag)
    {
        this->tuoleft = int(floor((this->taonum - int(sum / taoTotuo)) * taoTotuo));
        this->tuo_last_packed = this->tuonum - this->tuoleft;
        /* if (sum != this->tuo_last_packed)
         {
             sum = this->tuo_last_packed;
         }*/
        this->weight_last_packed = this->tuo_last_packed * this->weightpertuo;
        this->weightleft = this->tuoleft * this->weightpertuo;
        divided_flag = 1;
    }
    else if (divided_flag && sum)
    {
        this->tuoleft = this->tuoleft - int(int(sum / taoTotuo) * taoTotuo);
        this->tuo_last_packed = int(int(sum / taoTotuo) * taoTotuo);
        this->weight_last_packed = this->tuo_last_packed * this->weightpertuo;
        this->weightleft = this->tuoleft * this->weightpertuo;
    }
    else
    {
        tuo_last_packed = tuoleft;
        weight_last_packed = weightleft;
        weightleft = 0;
        tuoleft = 0;
    }
}

car orderdata::SelectEmptyCar(vector<cartype> CarTypeVec, vector<car>& CarSequence) //cartype �ɴ�С����
{
    int* StrategyResult;
    car firstcar, secondcar;
    double tao2tuo;
    if (!this->carshareflag) //��ֹƴ��
    {
        if (this->devisionflag) //��Ҫ��װ
        {
            StrategyResult = PackageStrategySelect(CarTypeVec[3], *this);
            //  ����Ҫ��������ֻ�ܰ��ײ�� 
            tao2tuo = double(this->tuonum) / double(this->taonum);
            UpdateThisOrder(StrategyResult[0], tao2tuo);
            firstcar = car(CarTypeVec[3]);
            firstcar.UpdateCapacity(*this);
            //�˴�����ֱ����UpdateCapacity ����
            CarSequence.push_back(firstcar);
            //  ����ʣ�����˴��ٶ�һ���������ֻ��װ����
            secondcar = TraverseAllType(CarTypeVec);
            CarSequence.push_back(secondcar);
        }
        else if (!this->devisionflag) // �����װ
        {
            firstcar = TraverseAllType(CarTypeVec);
            CarSequence.push_back(firstcar);
            secondcar = firstcar;
        }
        else
            std::cout << "-------------������" << this->ordernum << "devisionflag δ����-----------------";
    }
    else if (this->carshareflag) // ����ƴ��
    {
        if (this->devisionflag) //������Ҫ��װ�Ŀ�ƴ����������ǰ���õĲ������ȿ�һ�����ĳ��ٽ�ʣ�µĲ�����³�
        {
            if (!this->divided_flag) //��û�з�װ������ѡһ���ճ����ѱ�־λ��1
            {
                StrategyResult = PackageStrategySelect(CarTypeVec[0], *this);
                //����Ҫ��������ֻ�ܰ��ײ�� 
                tao2tuo = double(this->tuonum) / double(this->taonum);
                UpdateThisOrder(StrategyResult[0], tao2tuo);
                firstcar = car(CarTypeVec[0]);
                firstcar.UpdateCapacity(*this, StrategyResult[1]);
                CarSequence.push_back(firstcar);
                secondcar = firstcar;
            }
            else
            {
                secondcar = TraverseAllType(CarTypeVec);
            }
        }
        else if (!this->devisionflag) // �����װ
        {
            secondcar = TraverseAllType(CarTypeVec); // ���������װ�Ŀ�ƴ���Ķ�������Ҫ�жϿճ��;ɳ��ĸ��ɱ����ͣ�����ҵ��ճ�����ֱ��ѡ����Ӧ�ȽϺ���ȷ������
            //firstcar.UpdateCapaciity(*this);
        }
        else
            std::cout << "-------------������" << this->ordernum << "devisionflagδ����-----------------";
    }
    else
        std::cout << "-------------������" << this->ordernum << "carshareflagδ����-----------------";

    return secondcar;
}

vector<car> orderdata::SelectOneUsedCar(vector<car>& CarSequence)
{
    int sum;
    vector<car> AvailableCarSeq;
    for (vector<car>::iterator iter = CarSequence.begin(); iter != CarSequence.end(); iter++)
    {
        if (!iter->FullFlag)
        {
            sum = PackageStrategy2(*iter, *this);
            if (sum >= this->tuoleft)
            {
                AvailableCarSeq.push_back((*iter));
            }
        }
    }
    return AvailableCarSeq;
}

// -----------------------------------------------------�������޸ĺ�SelectEmptyCar--------------------------------------------------
car orderdata::SelectEmptyCar(vector<cartype> CarTypeVec, vector<car>& CarSequence, int num, double& total_cost, const vector<distancedata>& DistanceVec) //cartype �ɴ�С����
{
    int* StrategyResult;
    car firstcar, secondcar;
    double tao2tuo;
    if (!this->carshareflag) //��ֹƴ��
    {
        if (this->devisionflag) //��Ҫ��װ
        {
            StrategyResult = PackageStrategySelect(CarTypeVec[0], *this);
            //  ����Ҫ��������ֻ�ܰ��ײ�� 
            tao2tuo = double(this->tuonum) / double(this->taonum);
            UpdateThisOrder(StrategyResult[0], tao2tuo);
            firstcar = car(CarTypeVec[0]);
            firstcar.UpdateCapacity(*this);
            CarSequence.push_back(firstcar);
            //  ����ʣ�����˴��ٶ�һ���������ֻ��װ����
            secondcar = TraverseAllType(CarTypeVec);
            CarSequence.push_back(secondcar);
        }
        else if (!this->devisionflag) // �����װ
        {
            firstcar = TraverseAllType(CarTypeVec);
            CarSequence.push_back(firstcar);
            secondcar = firstcar;
        }
        else
            std::cout << "-------------������" << this->ordernum << "devisionflag δ����-----------------";
    }
    else if (this->carshareflag) // ����ƴ��
    {
        if (this->devisionflag) //������Ҫ��װ�Ŀ�ƴ����������ǰ���õĲ������ȿ�һ�����ĳ��ٽ�ʣ�µĲ�����³�
        {
            if (!this->divided_flag) //��û�з�װ������ѡһ���ճ����ѱ�־λ��1
            {
                int sum;
                firstcar = car(CarTypeVec[0]);
                sum = SkylineStrategy(firstcar, *this);
                //����Ҫ��������ֻ�ܰ��ײ�� 
                tao2tuo = double(this->tuonum) / double(this->taonum);
                UpdateThisOrder(sum, tao2tuo);
                if (sum != this->tuo_last_packed)
                {
                    sum = SkylineStrategy(firstcar, *this, this->tuo_last_packed);// �����װ��������˵�����ײ��ʱ����������װ�Ĳ���������
                }
                firstcar.UpdateCapacity(*this, bool(0));
                CarSequence.push_back(firstcar);
                secondcar = firstcar;
            }
            else
            {
                secondcar = TraverseAllType(CarSequence, CarTypeVec, 1, total_cost, DistanceVec);
                //secondcar = TraverseAllType_o(CarSequence, CarTypeVec, 1, total_cost, DistanceVec);
                //int sum;
                //int sum;
                //sum = SkylineStrategy(secondcar);
            }
        }
        else if (!this->devisionflag) // �����װ
        {
            secondcar = TraverseAllType(CarSequence, CarTypeVec, 1, total_cost); // ���������װ�Ŀ�ƴ���Ķ�������Ҫ�жϿճ��;ɳ��ĸ��ɱ����ͣ�����ҵ��ճ�����ֱ��ѡ����Ӧ�ȽϺ���ȷ������
            //secondcar = TraverseAllType_o(CarSequence, CarTypeVec, 1, total_cost, DistanceVec);
            //int sum;
            //int sum;
            //sum = SkylineStrategy(secondcar);
        }
        else
            std::cout << "-------------������" << this->ordernum << "devisionflagδ����-----------------";
    }
    else
        std::cout << "-------------������" << this->ordernum << "carshareflagδ����-----------------";

    return secondcar;
}
// ��������߼��㳵��ʣ������ĺ���
double CalculateRemainingArea(const car& my_car) {
    double total_area = 0.0;
    double car_total_length = my_car.thiscartype.length; // �����ܳ���
    for (const auto& line : my_car.RealLinesVec) {
        if (line.y < 0) continue; // ����ʧЧ�������
        double line_width = line.x2 - line.x1; // ����ߵĿ�������
        double remaining_length = car_total_length - line.y; // �������ʣ�೤��
        if (remaining_length < 0) remaining_length = 0; // ���⸺�������䣩
        total_area += line_width * remaining_length; // �ۼӵ�������ߵĿ������
    }
    return total_area;
}
double calculate_dnn_route_distance(const std::vector<orderdata>& orders, const std::string& start_point) {
    if (orders.empty()) {
        return 0.0;
    }

    double total_distance = 0.0;
    std::string current_location = start_point;
    std::vector<orderdata> remaining_orders = orders; // ����һ�����޸ĵĸ���

    while (!remaining_orders.empty()) {
        double min_distance = std::numeric_limits<double>::max();
        auto nearest_order_it = remaining_orders.end();

        // �ҵ��뵱ǰλ���������һ������
        for (auto it = remaining_orders.begin(); it != remaining_orders.end(); ++it) {
            DistanceKey key = { current_location, it->end };
            auto disIter = g_distanceMap.find(key);
            if (disIter != g_distanceMap.end() && disIter->second < min_distance) {
                min_distance = disIter->second;
                nearest_order_it = it;
            }
        }

        // ����ҵ���һ������Ķ���
        if (nearest_order_it != remaining_orders.end()) {
            total_distance += min_distance;
            current_location = nearest_order_it->end; // ���µ�ǰλ��
            remaining_orders.erase(nearest_order_it); // �Ӵ����б����Ƴ��ѷ��ʵĶ���
        }
        else {
            // ������κ�һ�����Ҳ������κ�ʣ�ඩ����·��������Ϊ����·���滮ʧ��
            return std::numeric_limits<double>::max();
        }
    }
    return total_distance;
}
// -----------------------------------------------------�������޸ĺ�SelectOneUsedCar�������޸ģ�--------------------------------------------------
vector<car> orderdata::SelectOneUsedCar(vector<car>& CarSequence, int num)
{
    int sum;
    vector<car> AvailableCarSeq;
    // �����������ó���
    for (vector<car>::iterator iter = CarSequence.begin(); iter != CarSequence.end(); iter++)
    {

        count3++;
        // ֱ���������س��� + ʣ�����ز���ĳ�������ǰ���ˣ�������Ч���㣩
        if (iter->FullFlag || iter->thiscapacity.loadleft < weightleft)
        {
            continue; // ������һ��������������ִ�к������Լ���
        }
        double precise_area = CalculateRemainingArea(*iter);
        if (precise_area < this->tuoleft * package_length * package_width) {
            continue;
        }
        const auto& current_orders = iter->orderseq;
        // ���賵�������������
        const std::string& start_point = current_orders.back().start;
        double min_cmp;
        // 2. ���㳵����ǰ·�����ܾ��� (�ɱ���׼)
        double original_route_distance = calculate_dnn_route_distance(current_orders, start_point);

        // 3. ģ�⽫�¶������뵽�����Ķ���������
        std::vector<orderdata> new_orders = current_orders;
        new_orders.push_back(*this); // *this ���ǵ�ǰҪ����Ķ���

        // 4. ��������¶��������·���ܾ���
        double new_route_distance = calculate_dnn_route_distance(new_orders, start_point);

        //5. ������ʵ����·����ͳɱ�
        // ����κ�һ��·������ʧ�ܣ���������󣩣�����Ϊ�˳�������
        if (original_route_distance == std::numeric_limits<double>::max() ||
            new_route_distance == std::numeric_limits<double>::max()) {
            min_cmp = std::numeric_limits<double>::max(); // ���Ϊ������
        }
        else {
            // ��·���� = ��·������ - ԭ·������
            double detour_distance = new_route_distance - original_route_distance;
            // ���ճɱ� = ��·���� * ��λ�ɱ� + 500��ƴ���̶��ɱ���
            min_cmp = detour_distance * (iter->thiscartype.cost)+500;
        }
        if (min_cmp > min_cost) {
            continue;
        }
        count1++;
        sum = SkylineStrategy(*iter, *this);
        // ���Ե÷�������ֵ������ѡ�б�
        if (sum >= this->tuoleft)
        {
            count2++;
            AvailableCarSeq.push_back((*iter));
            min_cost = min_cmp;
        }
    }
    return AvailableCarSeq;
}

car orderdata::TraverseAllType(vector<cartype> CarTypeVec)  //��Բ���ƴ��������û�в�������߲���
{
    int sum;
    int* StrategyResult;
    bool packed_flag = 0;
    for (vector<cartype>::reverse_iterator r_iter = CarTypeVec.rbegin(); r_iter != CarTypeVec.rend(); r_iter++) //�˴��Ƿ������
    {
        if (r_iter->maxload >= this->weightleft)
        {
            StrategyResult = PackageStrategySelect(*r_iter, *this);
            sum = StrategyResult[0];
            if (sum >= this->tuoleft)
            {
                car thiscar(*r_iter);
                packed_flag = 1;
                thiscar.UpdateCapacity(*this, StrategyResult[1]);
                return thiscar;
            }
        }
    }
    if (!packed_flag)    //�ж�����������³�����װ���� E270050
    {
        car thiscar(CarTypeVec[0]);
        thiscar.UpdateCapacity(*this);
        sum = SkylineStrategy(thiscar, *this);
        return thiscar;
    }
}

std::pair<std::vector<orderdata>, double> DynamicNearestNeighborSort_Final(
    const std::string& start_point,
    const std::vector<orderdata>& orders_to_sort,
    double unit_cost)
{
    // 1. ��׳�Լ�飺����������
    if (orders_to_sort.empty()) {
        return { {}, 0.0 };
    }

    std::vector<orderdata> sorted_sequence;
    std::unordered_set<int> visited_indices;
    int n = orders_to_sort.size();

    // 2. �������������ҵ����������ĵ�һ������
    std::string current_location = start_point;
    int nearest_order_index = -1;
    float min_distance_to_start = std::numeric_limits<float>::max();

    for (int i = 0; i < n; ++i) {
        DistanceKey key = { current_location, orders_to_sort[i].end };
        auto disIter = g_distanceMap.find(key);
        if (disIter != g_distanceMap.end() && disIter->second < min_distance_to_start) {
            min_distance_to_start = disIter->second;
            nearest_order_index = i;
        }
    }

    // �������һ���������Ҳ�������ͼ���������⣩�����޷�����
    if (nearest_order_index == -1) {
        // ���Է��ؿ����л�ֻ������һ�����������У�ȡ����ҵ������
        return { {orders_to_sort[0]}, 0.0 };
    }

    // ���ҵ������������Ϊ·���ĵ�һ����
    sorted_sequence.push_back(orders_to_sort[nearest_order_index]);
    visited_indices.insert(nearest_order_index);
    current_location = orders_to_sort[nearest_order_index].end;

    // 3. ѭ������ʣ��·��
    while (visited_indices.size() < n) {
        float min_distance = std::numeric_limits<float>::max();
        int next_nearest_index = -1;

        for (int i = 0; i < n; ++i) {
            if (visited_indices.count(i)) {
                continue;
            }

            DistanceKey key = { current_location, orders_to_sort[i].end };
            auto disIter = g_distanceMap.find(key);
            if (disIter != g_distanceMap.end() && disIter->second < min_distance) {
                min_distance = disIter->second;
                next_nearest_index = i;
            }
        }

        if (next_nearest_index == -1) {
            // ����Ҳ�����һ���㣨�����ǵ�ͼ�������⣩�����޷�����������ѭ��
            break;
        }

        sorted_sequence.push_back(orders_to_sort[next_nearest_index]);
        visited_indices.insert(next_nearest_index);
        current_location = orders_to_sort[next_nearest_index].end;
    }

    // 4. ���������·�����ܳɱ�
    double total_distance = 0.0f;
    current_location = start_point; // ����Ϊ���

    for (const auto& ord : sorted_sequence) {
        DistanceKey key = { current_location, ord.end };
        auto disIter = g_distanceMap.find(key);
        if (disIter != g_distanceMap.end()) {
            total_distance += disIter->second;
        }
        current_location = ord.end; // ���µ�ǰλ��
    }

    double total_cost = total_distance * unit_cost;

    // 5. ���ؽ��
    return { sorted_sequence, total_cost };
}
int CountSameDestUnfinishedOrders(orderdata& target_order, vector<cartype> CarTypeVec,
    vector<string>* pending_reservations) {
    int count = 0;
    double load_need = 0;
    double area_need = 0;
    int sum = 0;
    bool exit = 0;
    car maxcar(CarTypeVec[0]);
    // 3. ԭ��select���������߼����ȳ�ʼ����
    select_1 = 1.0;
    select_2 = 1.0;
    select_3 = 1.0;
    select_4 = 1.0;
    vector<orderdata> SimOrderSeq;
    SimOrderSeq.clear(); // �������
    // 1. ���������� + ͳ�Ʊ���������/���
    SimOrderSeq.push_back(target_order);
    load_need += target_order.weightleft;
    double target_single_package_area = target_order.package_length * target_order.package_width;
    area_need += target_order.tuoleft * target_single_package_area;
    SkylineStrategy(maxcar, target_order);
    maxcar.UpdateCapacity(target_order, exit);

    // 2. ����δ��ɶ�����������������Ķ��������4����
    for (auto& order : g_unfinishedOrders) {
        if (OrderCapReached(SimOrderSeq.size())) {
            break;
        }
#if defined(SKIP_PREMERGE_ANCHOR) || defined(EXCLUSIVE_PREMERGE_RESERVATION)
        // The anchor is already present in SimOrderSeq.
        if (order.ordernum == target_order.ordernum) {
            continue;
        }
#endif
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
        // A future order reserved by an earlier anchor cannot be reused.
        if (g_premergeReservedOrders.find(order.ordernum) != g_premergeReservedOrders.end()) {
            continue;
        }
#endif
        DistanceKey key1;
        key1 = { SimOrderSeq.back().end, order.end };
        float distance_car_to_end = 0.0f;
        auto disIter1 = g_distanceMap.find(key1);
        if (disIter1 != g_distanceMap.end()) {
            distance_car_to_end = disIter1->second;
        }
        float distance_direct = 0.0f;
        DistanceKey base_key = { SimOrderSeq[0].start, SimOrderSeq[0].end };
        auto base_iter = g_distanceMap.find(base_key);
        if (base_iter != g_distanceMap.end()) {
            distance_direct += base_iter->second;
        }
        int i;
        // �ڶ������ۼӺ��������ġ�ǰһ���յ� �� ��ǰ�յ㡱����
        for (i = 1; i < SimOrderSeq.size(); i++) {
            DistanceKey step_key = { SimOrderSeq[i - 1].end, SimOrderSeq[i].end };
            auto step_iter = g_distanceMap.find(step_key);
            if (step_iter != g_distanceMap.end()) {
                distance_direct += step_iter->second;
            }
        }

        DistanceKey key3 = { target_order.start, order.end };
        float distance_start_to_end = 0.0f;
        auto disIter3 = g_distanceMap.find(key3);
        if (disIter3 != g_distanceMap.end()) {
            distance_start_to_end = disIter3->second;
        }
        double area_order = order.tuoleft * order.package_length * order.package_width;
        double load_order = order.weightleft;
        double load_total = load_order + load_need;
        double area_total = area_order + area_need;
        int rand1;
        int rand2;
        int rand;
        int rand_order;
        int rand_total;
        int share_permit = 0;
        if (load_need <= 8000)
            rand1 = 1;
        else if (load_need <= 14000)
            rand1 = 2;
        else if (load_need <= 24000)
            rand1 = 3;
        else
            rand1 = 4;
        if (area_need <= 16.56)
            rand2 = 1;
        else if (area_need <= 20.93)
            rand2 = 2;
        else if (area_need <= 30.25)
            rand2 = 3;
        else
            rand2 = 4;
        if (rand1 < rand2)
            rand = rand2;
        else
            rand = rand1;
        if (load_order <= 8000)
            rand1 = 1;
        else if (load_order <= 14000)
            rand1 = 2;
        else if (load_order <= 24000)
            rand1 = 3;
        else
            rand1 = 4;
        if (area_order <= 16.56)
            rand2 = 1;
        else if (area_order <= 20.93)
            rand2 = 2;
        else if (area_order <= 30.25)
            rand2 = 3;
        else
            rand2 = 4;
        if (rand1 < rand2)
            rand_order = rand2;
        else
            rand_order = rand1;
        if (load_total <= 8000)
            rand1 = 1;
        else if (load_total <= 14000)
            rand1 = 2;
        else if (load_total <= 24000)
            rand1 = 3;
        else
            rand1 = 4;
        if (area_total <= 16.56)
            rand2 = 1;
        else if (area_total <= 20.93)
            rand2 = 2;
        else if (area_total <= 30.25)
            rand2 = 3;
        else
            rand2 = 4;
        if (rand1 < rand2)
            rand_total = rand2;
        else
            rand_total = rand1;
        double car_type_price[4] = { 5.5,6.5,9,10 };
        // 1. ����һ�������¶�������ʱ����
        vector<orderdata> temp_seq_for_share = SimOrderSeq;
        temp_seq_for_share.push_back(order);

        // 2. �������ʱ���н��ж�̬��������ţ��õ�����·���ͳɱ�
        auto sorted_result = DynamicNearestNeighborSort_Final(target_order.start, temp_seq_for_share, car_type_price[rand_total - 1]);
        vector<orderdata> best_share_seq = sorted_result.first;
        double best_share_cost = sorted_result.second +500 * (SimOrderSeq.size() - 1); // �������ź������·���ɱ�
        double price_not = car_type_price[rand - 1] * distance_direct + car_type_price[rand_order - 1] * distance_start_to_end;
        int better = 1;
        if ((distance_direct + distance_car_to_end) * car_type_price[rand_total - 1] < best_share_cost) {
            best_share_cost = (distance_direct + distance_car_to_end) * car_type_price[rand_total - 1];
            better = 0;
        }
        double price_share = best_share_cost;
        // 5. �ɱ��Աȣ������Ƿ�����ƴ��
        if (price_share < price_not) {
            share_permit = 1;
        }
        if (share_permit) {
            int load = 0;
            load_need += order.weightleft;
            double single_package_area = order.package_length * order.package_width;
            area_need += order.tuoleft * single_package_area;
            if (load_need > 27000 || area_need > 40.25)
                break;
            sum = SkylineStrategy(maxcar, order);
            if (sum >= order.tuoleft) {
                if (better)
                    SimOrderSeq = sorted_result.first;
                else
                    SimOrderSeq.push_back(order);
                maxcar.UpdateCapacity(order, exit);
                count++;
                load = 1;
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
                if (pending_reservations != nullptr) {
                    pending_reservations->push_back(order.ordernum);
                }
#endif
                //double area_left = CalculateRemainingArea(maxcar);
                //std::cout << "count = " << count << std::endl;
                //std::cout << "arealeft = " << area_left << std::endl;
                //std::cout << "load_need = " << load_need << std::endl;
                //// ��ӡmaxcar��ʣ�����ء�ʣ���������������������֤�Ƿ���£�
                //std::cout << "maxcarʣ�����أ�" << maxcar.thiscapacity.loadleft << std::endl;
                //std::cout << "maxcar��װ��������" << maxcar.orderseq.size() << std::endl;
                //std::cout << "maxcar�����б�����" << maxcar.CarriedPackagesVec.size() << std::endl;
            }
            if (load != 1) {
                load_need -= order.weightleft;
                area_need -= order.tuoleft * single_package_area;
            }
        }
    }
    // ==================== �����޸ģ�����CarTypeVec��������С���ó��� ====================
    // ����ָ���ķ�ʽ�������CarTypeVec��rbegin/rend��
    int id = 4;
    int min_available_car_id = -1; // ��ʼ����С���ó���IDΪ��Чֵ
    if (count >= 1)
        min_available_car_id = id;
    int available_sign = 1;
    if (load_need <= 24000 && area_need <= 30.25 && count >= 1) {
        for (vector<cartype>::iterator iter = CarTypeVec.begin() + 1; iter != CarTypeVec.end(); ++iter) {
            available_sign = 1;
            car sharecar(*iter); // ��cartypeʵ����car���󣨿ճ���
            for (auto& share_order : SimOrderSeq) {
                if (available_sign == 0)
                    break;
                sum = SkylineStrategy(sharecar, share_order);
                sharecar.UpdateCapacity(share_order, exit);
                count1++;
                count2++;
                // ���Ե÷�������ֵ������ѡ�б�
                if (sum < share_order.tuoleft)
                {
                    available_sign = 0;
                }
            }
            id--;
            if (available_sign == 1) {
                min_available_car_id = id;
            }
            else
                break;
            if (min_available_car_id == 2 && (load_need > 8000 || area_need > 16.56))
                break;
            if (min_available_car_id == 3 && (load_need > 14000 || area_need > 20.93))
                break;
        }
    }
    //std::cout << "id = " << min_available_car_id << std::endl;
    //std::cout << "load_need = " << load_need << std::endl;
    // �����ҵ�����С���ó������ö�ӦselectΪ0.2
    if (min_available_car_id != -1) {
        switch (min_available_car_id) {
        case 1: select_1 = 1; break; // 1�ų�����С���ã���Ϊ0.2
        case 2: select_2 = 0.8; break;
        case 3: select_3 = 0.61; break;
        case 4: select_4 = 0.549; break;
        default: break; // ����������Ű�ʵ����չ
        }
    }
    else {
        // �޿��ó���ʱ�Ķ����߼����ɸ���ҵ�������
        select_4 = 1.0; // �������Ϊ1.0
    }
    // ==================================================================================

    return count;
}
car  orderdata::TraverseAllType(vector<car>& CarSequence, vector<cartype> CarTypeVec, int num, double& total_cost, const vector<distancedata>& DistanceVec)
{
    int sum = 0;
    bool packed_flag = 0;
    vector<string> pending_reservations;
    int same_dest_count = CountSameDestUnfinishedOrders(*this, CarTypeVec, &pending_reservations);
    car best_car;
    double min_total_cost = INT_MAX;
    // 4. ������������б���С����
    for (vector<cartype>::reverse_iterator r_iter = CarTypeVec.rbegin(); r_iter != CarTypeVec.rend(); r_iter++)
    {
        if (r_iter->maxload >= this->weightleft)
        {
            car thiscar(*r_iter);
            sum = SkylineStrategy(thiscar, *this);
            if (sum >= this->tuoleft)
            {
                // ========== ���ĸ���1����̬��ȡ���͵ȼ� ==========
                CarGrade car_grade = GetCarGrade(r_iter->maxload);
                // ========== ���ĸ���2����ȡ��Ӧ�ȼ����ݶȲ��� ==========
                GradeParam grade_param = GetGradeParam(car_grade);

                // ========== �ݶ��ۿۣ�ʹ�÷ּ����������ԭ�̶�ֵ�� ==========
                double discount_rate = 0;
                discount_rate = max(discount_rate, grade_param.max_discount);
                double current_cost = thiscar.thiscartype.cost * discount_rate;
                //std::cout << "1��" << select_1 << std::endl;
                //std::cout << "2��" << select_2 << std::endl;
                //std::cout << "3��" << select_3 << std::endl;
                //std::cout << "4��" << select_4 << std::endl;
                //std::cout << "�ɱ���" << current_cost << std::endl;
                //// ========== ���ʻ�ѡ�������ȼ��ж�+ʹ�÷ּ����� ==========
                //// ����1�����ȼ����塰�󳵡����˴����� ����/�ش��� Ϊ�󳵣�
                //bool is_big_car = (car_grade == GRADE_LARGE || car_grade == GRADE_XLARGE);
                //// ����2��ʹ�÷ּ����ʲ���
                //double big_car_prob = grade_param.prob_base +
                //    (same_dest_count / (double)MAX_SAME_DEST) * (grade_param.prob_max - grade_param.prob_base);
                //big_car_prob = min(big_car_prob, grade_param.prob_max);

                // ����3�����ʻ������ɱ������󳵵�����
                //if (is_big_car) {
                //    current_cost = current_cost * (1 - big_car_prob);
                //}

                // ========== ����ԭ���߼���ѡ�ۺϳɱ���͵ĳ��� ==========
                if (current_cost < min_total_cost)
                {
                    min_total_cost = current_cost;
                    best_car = thiscar;
                    packed_flag = 1;
                }
            }
        }
    }
    select_1 = 1;
    select_2 = 1;
    select_3 = 1;
    select_4 = 1;
    // 5. �����߼�����ȫ����ԭ�д��룩
    if (packed_flag) {
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
        best_car.pending_premerge_reservations = pending_reservations;
#endif
        return best_car;
    }
    if (!packed_flag)
    {
        while (sum < this->tuoleft)
        {
            double tao2tuo = double(this->tuonum) / double(this->taonum);
            car thiscar(CarTypeVec[0]);
            sum = SkylineStrategy(thiscar, *this);
            this->UpdateThisOrder(sum, tao2tuo);
            if (sum != this->tuo_last_packed)
            {
                sum = SkylineStrategy(thiscar, *this, this->tuo_last_packed);
            }
            thiscar.UpdateCapacity(*this, bool(0));
            double distance = GetDistance(DistanceVec, this->start, this->end);
            total_cost += distance * thiscar.thiscartype.cost;
            thiscar.order_cost.push_back(distance * thiscar.thiscartype.cost);
            CarSequence.push_back(thiscar);
        }

        for (vector<cartype>::reverse_iterator r_iter = CarTypeVec.rbegin(); r_iter != CarTypeVec.rend(); r_iter++)
        {
            if (r_iter->maxload >= this->weightleft)
            {
                car thiscar(*r_iter);
                sum = SkylineStrategy(thiscar, *this);
                if (sum >= this->tuoleft)
                {
                    packed_flag = 1;
                    return thiscar;
                }
            }
        }
    }
}
// -----------------------------------------------------������ԭ����TraverseAllType--------------------------------------------------
car  orderdata::TraverseAllType_o(vector<car>& CarSequence, vector<cartype> CarTypeVec, int num, double& total_cost, const vector<distancedata>& DistanceVec)
{
    int sum = 0;
    bool packed_flag = 0;
    for (vector<cartype>::reverse_iterator r_iter = CarTypeVec.rbegin(); r_iter != CarTypeVec.rend(); r_iter++) //�˴��Ƿ������
    {
        if (r_iter->maxload >= this->weightleft)
        {
            car thiscar(*r_iter);
            sum = SkylineStrategy(thiscar, *this);
            if (sum >= this->tuoleft)
            {
                packed_flag = 1;
                return thiscar;
            }
        }
    }

    if (!packed_flag)    //�ж�����������³�����װ���� E270050
    {
        while (sum < this->tuoleft)
        {
            double tao2tuo = double(this->tuonum) / double(this->taonum);
            car thiscar(CarTypeVec[0]);
            sum = SkylineStrategy(thiscar, *this);
            this->UpdateThisOrder(sum, tao2tuo);
            if (sum != this->tuo_last_packed)
            {
                sum = SkylineStrategy(thiscar, *this, this->tuo_last_packed);// �����װ��������˵�����ײ��ʱ����������װ�Ĳ���������
            }
            thiscar.UpdateCapacity(*this, bool(0));
            double distance = GetDistance(DistanceVec, this->start, this->end);
            total_cost += distance * thiscar.thiscartype.cost;
            thiscar.order_cost.push_back(distance * thiscar.thiscartype.cost);
            CarSequence.push_back(thiscar);
        }

        for (vector<cartype>::reverse_iterator r_iter = CarTypeVec.rbegin(); r_iter != CarTypeVec.rend(); r_iter++) //�˴��Ƿ������
        {
            if (r_iter->maxload >= this->weightleft)
            {
                car thiscar(*r_iter);
                sum = SkylineStrategy(thiscar, *this);
                if (sum >= this->tuoleft)
                {
                    packed_flag = 1;
                    return thiscar;
                }
            }
        }
    }
    //car thiscar(CarTypeVec[0]);
    //int sum = this->SkylineStrategy(thiscar);
    //return thiscar;
}
// ===================== ���޸Ĵ˺���������ȫ�ֹ�ϣ����������1�Σ� =====================
car orderdata::FindMinCost(const vector<distancedata>& DistanceVec, vector<car>& AvailableCarSeq, double& total_cost)
{
    int count = 0;
    int size = AvailableCarSeq.size();
    float this_distance;
    double* cost_tmp = new double[size];
    string last_stop;
    car best_car;
    // ���״ε���ʱ��ʼ����ϣ��������ֱ�Ӹ��ã����ظ�����������
    InitGlobalDistanceMap(DistanceVec);

    // ����ı���
    // std::vector<car> AvailableCarSeq;
    // double* cost_tmp = new double[AvailableCarSeq.size()];
    // int count = 0;
    // float this_distance;

    // --- ���������޸ĺ�� for ѭ�� ---
    for (auto iter = AvailableCarSeq.begin(); iter != AvailableCarSeq.end() - 1; iter++)
    {
        // 1. ��ȡ������ǰ��·����Ϣ
        const auto& current_orders = iter->orderseq;
        // ���賵�������������
        const std::string& start_point = current_orders.back().start;

        // 2. ���㳵����ǰ·�����ܾ��� (�ɱ���׼)
        double original_route_distance = calculate_dnn_route_distance(current_orders, start_point);

        // 3. ģ�⽫�¶������뵽�����Ķ���������
        std::vector<orderdata> new_orders = current_orders;
        new_orders.push_back(*this); // *this ���ǵ�ǰҪ����Ķ���

        // 4. ��������¶��������·���ܾ���
        double new_route_distance = calculate_dnn_route_distance(new_orders, start_point);

        // 5. ������ʵ����·����ͳɱ�
        // ����κ�һ��·������ʧ�ܣ���������󣩣�����Ϊ�˳�������
        if (original_route_distance == std::numeric_limits<double>::max() ||
            new_route_distance == std::numeric_limits<double>::max()) {
            cost_tmp[count] = std::numeric_limits<double>::max(); // ���Ϊ������
        }
        else {
            // ��·���� = ��·������ - ԭ·������
            double detour_distance = new_route_distance - original_route_distance;
            // ���ճɱ� = ��·���� * ��λ�ɱ� + 500��ƴ���̶��ɱ���
            cost_tmp[count] = detour_distance * (iter->thiscartype.cost) +500;
        }
        count++;
    }

    last_stop = "����";
    DistanceKey lastKey = { last_stop, this->end };
    auto lastDisIter = g_distanceMap.find(lastKey); // ֱ�Ӳ�ȫ�ֹ�ϣ��
    if (lastDisIter != g_distanceMap.end()) {
        this_distance = lastDisIter->second;
        if (size == count + 1)
            cost_tmp[count] = this_distance * (*(AvailableCarSeq.end() - 1)).thiscartype.cost;
        else
            cout << "------------------���� FindMinCost ��������--------------------------" << endl;
        
    }

    double min_cost = *min_element(cost_tmp, cost_tmp + size);
    int min_cost_position = min_element(cost_tmp, cost_tmp + size) - cost_tmp;
    total_cost += cost_tmp[min_cost_position];
    best_car = AvailableCarSeq[min_cost_position];
#ifdef EXCLUSIVE_PREMERGE_RESERVATION
    // The last candidate is the newly constructed empty vehicle. Commit its
    // speculative reservations only when FindMinCost actually selects it.
    if (min_cost_position == size - 1) {
        for (const auto& ordernum : best_car.pending_premerge_reservations) {
            g_premergeReservedOrders.insert(ordernum);
        }
    }
    best_car.pending_premerge_reservations.clear();
#endif
    best_car.order_cost.push_back(cost_tmp[min_cost_position]);
    return best_car;
}

// ===================== ���޸Ĵ˺���������ȫ�ֹ�ϣ����������1�Σ� =====================
double GetDistance(const vector<distancedata>& DistanceVec, string start, string end)
{
    // ���״ε���ʱ��ʼ����ϣ��
    InitGlobalDistanceMap(DistanceVec);

    DistanceKey key = { start, end };
    auto iter = g_distanceMap.find(key); // ֱ�Ӳ�ȫ�ֹ�ϣ����O(1)��
    if (iter != g_distanceMap.end()) {
        return iter->second;
    }
    return 0.0;
}

ostream& operator<<(ostream& out, tuple<double, double, int> A)
{
    out << std::get<0>(A) << " " << std::get<1>(A) << " " << std::get<2>(A) << endl;
    return out;
}