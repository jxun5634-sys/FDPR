#pragma once
#include "coin/Cbc_C_Interface.h"
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace modern {
struct ModelTimeLimit : std::runtime_error {using std::runtime_error::runtime_error;};
// Native CBC; no Python process and no wall-clock or node cutoff.
class CbcModel {
    Cbc_Model* model_ = Cbc_newModel();
    int columns_ = 0;
    double local_limit_ = 0;
public:
    explicit CbcModel(double local_limit=0) : local_limit_(local_limit) {
        if (!model_) throw std::runtime_error("CBC model allocation failed");
        Cbc_setLogLevel(model_, 0);
        Cbc_setObjSense(model_, 1);
        Cbc_setAllowableGap(model_, 0);
        Cbc_setAllowableFractionGap(model_, 0);
        // Engineering reproducibility settings, not claimed as paper calibration.
        Cbc_setParameter(model_, "randomSeed", "1");
        Cbc_setParameter(model_, "randomCbcSeed", "1");
    }
    ~CbcModel() { Cbc_deleteModel(model_); }
    CbcModel(const CbcModel&) = delete;
    CbcModel& operator=(const CbcModel&) = delete;
    int binary(double cost = 0) {
        std::string name = "x" + std::to_string(columns_);
        Cbc_addCol(model_, name.c_str(), 0, 1, cost, 1, 0, nullptr, nullptr);
        return columns_++;
    }
    void row(const std::vector<int>& indices, const std::vector<double>& values, char sense, double rhs) {
        if (indices.size() != values.size()) throw std::runtime_error("CBC row size mismatch");
        Cbc_addRow(model_, "", int(indices.size()), indices.data(), values.data(), sense, rhs);
    }
    std::vector<double> solve() {
        eq::checkpoint();
        if(eq::enabled) {
            Cbc_setParameter(model_, "timeMode", "elapsed");
            double remaining=std::chrono::duration<double>(eq::deadline-eq::Clock::now()).count();
            if(local_limit_>0)remaining=std::min(remaining,local_limit_);
            Cbc_setMaximumSeconds(model_, std::max(1e-6,remaining));
        }
        Cbc_solve(model_);
        eq::checkpoint();
        if(!Cbc_isProvenOptimal(model_) && (Cbc_isSecondsLimitReached(model_) || Cbc_secondaryStatus(model_)==4))
            throw ModelTimeLimit("CBC time limit; status="+std::to_string(Cbc_status(model_))+", secondary="+std::to_string(Cbc_secondaryStatus(model_)));
        if (!Cbc_isProvenOptimal(model_))
            throw std::runtime_error("CBC did not prove optimality; paper stage incomplete");
        const double* solution = Cbc_bestSolution(model_);
        if (!solution) throw std::runtime_error("CBC optimal status has no integer solution");
        std::vector<double> result(solution, solution + columns_);
        for (double value : result)
            if (!std::isfinite(value) || std::abs(value - std::round(value)) > 1e-6 || value < -1e-6 || value > 1 + 1e-6)
                throw std::runtime_error("CBC returned invalid binary solution");
        return result;
    }
    int status() const { return Cbc_status(model_); }
    double objective() const { return Cbc_getObjValue(model_); }
};
} // namespace modern
