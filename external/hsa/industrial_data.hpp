#pragma once
#include "hsa_packing.hpp"
#include <array>
#include <fstream>
#include <map>
#include <string>

namespace hsa {
struct Vehicle { double capacity, rate, length, width; };
inline const std::array<Vehicle,4> vehicles{{{8000,5.5,7.2,2.3}, {14000,6.5,9.1,2.3},
                                           {24000,9,12.1,2.5}, {27000,10,16.1,2.5}}};
struct Order {
    std::string id, start, end;
    int quantity = 0;
    double weight = 0, length = 0, width = 0;
    double area() const { return quantity * length * width; }
};
struct IndustrialData {
    std::vector<Order> orders;
    std::map<std::pair<std::string,std::string>,double> distances;
    double distance(const std::string& a, const std::string& b) const {
        auto found = distances.find({a,b});
        if (found != distances.end()) return found->second;
        if (a == b) return 0;
        throw std::runtime_error("missing distance: " + a + " -> " + b);
    }
};
inline std::vector<std::string> csv_record(const std::string& line) {
    std::vector<std::string> values; std::string field; bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        char c = line[i];
        if (c == '"') {
            if (quoted && i+1 < line.size() && line[i+1] == '"') { field += '"'; ++i; }
            else quoted = !quoted;
        } else if (c == ',' && !quoted) { values.push_back(field); field.clear(); }
        else if (c != '\r' || i+1 != line.size()) field += c;
    }
    if (quoted) throw std::runtime_error("unterminated CSV quote / multiline record unsupported");
    values.push_back(field); return values;
}
inline double number(const std::string& input) {
    std::size_t n = 0; double v = std::stod(input,&n);
    if (!std::isfinite(v) || input.find_first_not_of(" \t\r",n) != std::string::npos)
        throw std::runtime_error("invalid numeric input");
    return v;
}
inline IndustrialData load_industrial(const std::string& orders_path, const std::string& distance_path,
                                      bool fixed_input, const Stop& stop) {
    IndustrialData data; std::string line;
    std::ifstream orders(orders_path);
    if (!orders || !std::getline(orders,line)) throw std::runtime_error("cannot read orders CSV");
    while (std::getline(orders,line)) {
        if (stop()) throw std::runtime_error("deadline during input loading");
        if (line.empty() || line == "\r") continue;
        auto f = csv_record(line);
        if (f.size() < 11) throw std::runtime_error("order record has fewer than 11 fields");
        double quantity = number(f[5]);
        if (quantity <= 0 || quantity > 1000000 || quantity != std::floor(quantity))
            throw std::runtime_error("invalid order quantity");
        Order order{f[0],f[2],f[3],int(quantity),number(f[6]),number(f[8]),number(f[9])};
        if (order.weight <= 0 || order.length <= 0 || order.width <= 0)
            throw std::runtime_error("nonpositive order dimensions or weight");
        if (fixed_input) { data.orders.push_back(order); continue; }
        // Legacy input contract only. Frozen B3 inputs MUST use fixed_input=true.
        const auto& v = vehicles.back();
        double grid = std::max(std::floor(v.length/order.length)*std::floor(v.width/order.width),
                               std::floor(v.length/order.width)*std::floor(v.width/order.length));
        double limit = std::min({double(order.quantity), std::floor(v.capacity/(order.weight/order.quantity)),
                                 std::floor(v.length*v.width/(order.length*order.width)), grid});
        if (limit < 1) throw std::runtime_error("unloadable order under shared split contract");
        int cap = int(limit);
        for (int offset = 0; offset < order.quantity; offset += cap) {
            auto part = order; part.quantity = std::min(cap,order.quantity-offset);
            part.weight = part.quantity * order.weight / order.quantity;
            if (cap < order.quantity) part.id += "_sub_" + std::to_string(offset/cap+1);
            data.orders.push_back(std::move(part));
        }
    }
    std::ifstream distances(distance_path);
    if (!distances || !std::getline(distances,line)) throw std::runtime_error("cannot read distance CSV");
    while (std::getline(distances,line)) {
        if (stop()) throw std::runtime_error("deadline during distance loading");
        if (line.empty() || line == "\r") continue;
        auto f = csv_record(line);
        if (f.size() < 3) throw std::runtime_error("invalid distance record");
        double d = number(f[2]);
        if (d < 0) throw std::runtime_error("negative distance");
        data.distances[{f[0],f[1]}] = data.distances[{f[1],f[0]}] = d;
    }
    if (data.orders.empty()) throw std::runtime_error("empty order input");
    return data;
}
} // namespace hsa
