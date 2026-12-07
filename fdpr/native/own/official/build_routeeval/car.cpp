#include "combo_car.h"
#include "car.h"
#include "PackingStrategy.h"
#include "Problems.h"
#include <numeric>


car::car()
{
    ;
}

car::car(cartype cartype1)
{
    thiscartype = cartype1;
    thiscapacity.loadleft = thiscartype.maxload;
    thiscapacity.lengthleft = thiscartype.length;
    thiscapacity.widthleft = thiscartype.width;
    thiscapacity.arealeft = thiscartype.length * thiscartype.width;
    RealLinesVec.push_back({ 0,0, thiscartype.width });
}

void car::UpdateCapacity(orderdata order1, bool car_exit, car secondcar)
{
    if (!car_exit)
    {
        RealLinesVec = TempLinesVec;
        CarriedPackagesVec.push_back(tuple< double, double, int >(order1.package_length, order1.package_width, order1.tuo_last_packed));
    }
    else
    {
        TempLinesVec = secondcar.TempLinesVec;
        RealLinesVec = TempLinesVec;
        CarriedPackagesVec.push_back(tuple< double, double, int >(order1.package_length, order1.package_width, order1.tuo_last_packed));
        order_cost.push_back(*(secondcar.order_cost.end() - 1));
    }

    if (!order1.carshareflag) // �ó���װ��������ƴ��
    {
        FullFlag = 1;
        thiscapacity.loadleft = 0;
        thiscapacity.lengthleft = 0;
        thiscapacity.widthleft = 0;
        orderseq.push_back(order1);
    }
    else
    {
        thiscapacity.loadleft = thiscapacity.loadleft - order1.weight_last_packed;
        ////����ʣ�೤��
        ////thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double( order1.tuo_last_packed ) / double(floor((this->thiscartype.width / order1.widthpertuo)))) * order1.lengthpertuo;
        //thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double(order1.tuo_last_packed) / double(floor((this->thiscartype.width / order1.lengthpertuo)))) * order1.widthpertuo;

      /*  if (thiscapacity.lengthleft < -0.1)
        {
            cout << "------------------------ʣ�೤�ȸ����쳣: " << order1.ordernum << ":" << thiscartype.type << ":" << thiscapacity.lengthleft << "--------------" << endl;
        }*/

        if (thiscapacity.lengthleft < min_length)
        {
            orderseq.push_back(order1);
            FullFlag = 1;
        }

        else
        {
            orderseq.push_back(order1);
        }
    }

    if (OrderCapJustReached(orderseq.size()))
        FullFlag = 1;


}

void car::UpdateCapacity(orderdata order1, int Strategynum)
{
    if (!order1.carshareflag) // �ó���װ��������ƴ��
    {
        FullFlag = 1;
        thiscapacity.loadleft = 0;
        thiscapacity.lengthleft = 0;
        thiscapacity.widthleft = 0;
        thiscapacity.arealeft = 0;
        orderseq.push_back(order1);
    }
    else // ����ƴ��ʱ
    {
        thiscapacity.loadleft = thiscapacity.loadleft - order1.weight_last_packed;
         //����ʣ�೤��
        /* if (Strategynum == 1)
          {
             thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double( order1.tuo_last_packed ) / double(floor((this->thiscartype.width / order1.widthpertuo)))) * order1.lengthpertuo;
             thiscapacity.widthleft = thiscapacity.widthleft - floor((this->thiscartype.width / order1.widthpertuo)) * order1.widthpertuo;
             thiscapacity.arealeft = thiscartype.width * thiscapacity.lengthleft + thiscartype.length * thiscapacity.widthleft - thiscapacity.lengthleft * thiscapacity.widthleft;
          }

         else if (Strategynum == 2)
         {
             thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double(order1.tuo_last_packed) / double(floor((this->thiscartype.width / order1.lengthpertuo)))) * order1.widthpertuo;
             thiscapacity.widthleft = thiscapacity.widthleft - floor((this->thiscartype.width / order1.lengthpertuo)) * order1.lengthpertuo;
             thiscapacity.arealeft = thiscartype.width * thiscapacity.lengthleft + thiscartype.length * thiscapacity.widthleft - thiscapacity.lengthleft * thiscapacity.widthleft;
         }*/


         /*if (thiscapacity.lengthleft < -0.1)
         {
             cout << "------------------------ʣ�೤�ȸ����쳣: " << order1.ordernum << ":" << thiscartype.type << ":" << thiscapacity.lengthleft << "--------------" << endl;
         }*/

        if (thiscapacity.lengthleft < min_length)
        {
            orderseq.push_back(order1);
            FullFlag = 1;
        }

        else
        {
            orderseq.push_back(order1);
        }
    }

    if (OrderCapJustReached(orderseq.size()))
        FullFlag = 1;
}

void car::UpdateCapacity(orderdata order1)
{
    if (!order1.carshareflag) // �ó���װ��������ƴ��
    {
        FullFlag = 1;
        thiscapacity.loadleft = 0;
        thiscapacity.lengthleft = 0;
        thiscapacity.widthleft = 0;
        orderseq.push_back(order1);
    }
    else
    {
        thiscapacity.loadleft = thiscapacity.loadleft - order1.weight_last_packed;
        ////����ʣ�೤��
        ////thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double( order1.tuo_last_packed ) / double(floor((this->thiscartype.width / order1.widthpertuo)))) * order1.lengthpertuo;
        //thiscapacity.lengthleft = thiscapacity.lengthleft - ceil(double(order1.tuo_last_packed) / double(floor((this->thiscartype.width / order1.lengthpertuo)))) * order1.widthpertuo;

      /*  if (thiscapacity.lengthleft < -0.1)
        {
            cout << "------------------------ʣ�೤�ȸ����쳣: " << order1.ordernum << ":" << thiscartype.type << ":" << thiscapacity.lengthleft << "--------------" << endl;
        }*/

        if (thiscapacity.lengthleft < min_length)
        {
            orderseq.push_back(order1);
            FullFlag = 1;
        }

        else
        {
            orderseq.push_back(order1);
        }
    }

    if (OrderCapJustReached(orderseq.size()))
        FullFlag = 1;
}

bool car::operator == (const car& b)
{
    if (thiscartype.type == b.thiscartype.type && thiscapacity.arealeft == b.thiscapacity.arealeft && RealLinesVec[0].y == b.RealLinesVec[0].y)
    {
        if (this->orderseq.size() && b.orderseq.size() && this->orderseq[0].ordernum == b.orderseq[0].ordernum)
            return true;
        else
            return false;
    }
    else
        return false;
}

#ifdef FINAL_SKYLINE_DOWNSIZE
int g_last_downgraded_routes = 0;
int g_last_downsize_weight_rejects = 0;
int g_last_downsize_area_rejects = 0;
int g_last_downsize_skyline_checks = 0;

static int PackedQuantityForDownsize(const orderdata& order) {
    return order.tuo_last_packed > 0 ? order.tuo_last_packed : order.tuonum;
}

static double PackedWeightForDownsize(const orderdata& order, int quantity) {
    return order.weight_last_packed > 0
        ? order.weight_last_packed
        : quantity * order.weightpertuo;
}

static bool RepackRouteWithSkyline(const car& source, const cartype& target, car& repacked) {
    if (!ComboRepack(source.orderseq, target, repacked)) return false;
    repacked.stop_times = source.stop_times;
    return true;
}
#endif

void AdjustCarSequence(vector<car>& CarSequence, vector<cartype> CarTypeVec)
{
#ifdef FINAL_SKYLINE_DOWNSIZE
    g_last_downgraded_routes = 0;
    g_last_downsize_weight_rejects = 0;
    g_last_downsize_area_rejects = 0;
    g_last_downsize_skyline_checks = 0;

    for (auto& route : CarSequence) {
        double total_weight = 0.0;
        double total_area = 0.0;
        for (const auto& order : route.orderseq) {
            const int quantity = PackedQuantityForDownsize(order);
            total_weight += PackedWeightForDownsize(order, quantity);
            total_area += quantity * order.package_length * order.package_width;
        }

        const double old_rate = route.thiscartype.cost;
        for (auto type_iter = CarTypeVec.rbegin(); type_iter != CarTypeVec.rend(); ++type_iter) {
            // CarTypeVec is ordered largest to smallest. Only test strictly smaller types.
            if (type_iter->maxload + EPS >= route.thiscartype.maxload) continue;
            if (total_weight > type_iter->maxload + EPS) {
                ++g_last_downsize_weight_rejects;
                continue;
            }
            if (total_area > type_iter->length * type_iter->width + EPS) {
                ++g_last_downsize_area_rejects;
                continue;
            }

            ++g_last_downsize_skyline_checks;
            car repacked;
            if (!RepackRouteWithSkyline(route, *type_iter, repacked)) continue;

            repacked.order_cost = route.order_cost;
            for (size_t i = 0; i < repacked.order_cost.size(); ++i) {
                const double merge_fee = i == 0 ? 0.0 : 500.0;
                const double variable_cost = std::max(0.0, repacked.order_cost[i] - merge_fee);
                repacked.order_cost[i] = variable_cost / old_rate * type_iter->cost + merge_fee;
            }
            route = repacked;
            ++g_last_downgraded_routes;
            break;
        }
    }
#else
    for (auto car_iter = CarSequence.begin(); car_iter != CarSequence.end(); car_iter++)
    {
        bool AdjustFlag = 0;
        sort(car_iter->RealLinesVec.begin(), car_iter->RealLinesVec.end(), IsYBigger);
        for (auto type_iter = CarTypeVec.end() - 1; type_iter > CarTypeVec.begin(); type_iter--)
        {
            if (car_iter->RealLinesVec[0].y < type_iter->length)
            {
                sort(car_iter->RealLinesVec.begin(), car_iter->RealLinesVec.end(), IsX1Smaller);
                if ((car_iter->RealLinesVec.end() - 1)->y < EPS && (car_iter->RealLinesVec.end() - 1)->x1 <= type_iter->width)
                {
                    double cost_before, cost_now;
                    cost_before = car_iter->thiscartype.cost;
                    cost_now = type_iter->cost;
                    AdjustFlag = 1;
                    car_iter->thiscartype = *type_iter;
                    for (auto cost_iter = car_iter->order_cost.begin(); cost_iter != car_iter->order_cost.end(); cost_iter++)
                    {
                        (*cost_iter) = (*cost_iter) / cost_before * cost_now;
                    }
                    break;
                }
            }
        }
        sort(car_iter->RealLinesVec.begin(), car_iter->RealLinesVec.end(), IsX1Smaller);
    }
#endif
}
