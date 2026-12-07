#pragma once
#include "legacy_industrial.hpp"
#include <cctype>
#include <set>
#include <stdexcept>

namespace modern {
inline double checked_number(const std::string& value) {
    size_t end = 0;
    double result = std::stod(value, &end);
    while (end < value.size() && std::isspace(static_cast<unsigned char>(value[end]))) ++end;
    if (end != value.size() || !std::isfinite(result)) throw std::runtime_error("invalid finite number: " + value);
    return result;
}
inline int checked_nonnegative_int(const std::string& value) {
    double number = checked_number(value);
    if (number < 0 || number > std::numeric_limits<int>::max() || number != std::floor(number))
        throw std::runtime_error("invalid nonnegative integer: " + value);
    return int(number);
}
// The frozen loader uses atoi/atof and silently skips malformed rows. Check the
// supported plain CSV format before calling it, without changing valid inputs.
inline void check_csv_input(const char* path, bool orders) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open input");
    std::string line;
    if (!std::getline(file, line)) throw std::runtime_error("input has no header");
    size_t count = 0, line_number = 1;
    std::set<std::string> ids;
    while (std::getline(file, line)) {
        ++line_number;
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        auto f = split_csv(line);
        try {
            if (line.find('"') != std::string::npos) throw std::runtime_error("quoted CSV is unsupported by frozen loader");
            if (orders) {
                if (f.size() < 11) throw std::runtime_error("short order row");
                if (f[0].empty() || f[2].empty() || f[3].empty() || !ids.insert(f[0]).second)
                    throw std::runtime_error("missing field or duplicate raw ID");
                int quantity = checked_nonnegative_int(f[5]);
                // Frozen atoi requires an integer spelling, not 1.0 or 1e2.
                if (f[5].find_first_not_of("0123456789 \t\r") != std::string::npos)
                    throw std::runtime_error("quantity must use decimal integer notation");
                double weight = checked_number(f[6]), length = checked_number(f[8]), width = checked_number(f[9]);
                if (quantity == 0 || weight <= 0 || length <= 0 || width <= 0)
                    throw std::runtime_error("nonpositive order data");
                double bounds[] = {27000.0 / (weight / quantity), 16.1 * 2.5 / (length * width),
                    std::max(std::floor(16.1 / length) * std::floor(2.5 / width),
                             std::floor(16.1 / width) * std::floor(2.5 / length))};
                for (double bound : bounds)
                    if (!std::isfinite(bound) || bound > std::numeric_limits<int>::max() / 2)
                        throw std::runtime_error("split arithmetic exceeds supported integer range");
                if (quantity > std::numeric_limits<int>::max() / 2)
                    throw std::runtime_error("quantity exceeds supported split loop range");
            } else {
                if (f.size() < 3 || f[0].empty() || f[1].empty()) throw std::runtime_error("short distance row");
                if (checked_number(f[2]) < 0) throw std::runtime_error("negative distance");
            }
        } catch (const std::exception& error) {
            throw std::runtime_error(std::string(path) + ":" + std::to_string(line_number) + ": " + error.what());
        }
        ++count;
    }
    if (count == 0) throw std::runtime_error("input has no data rows");
}
} // namespace modern
