#include "faults.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fms {

std::string to_string(GradualFaultType t) {
    switch (t) {
        case GradualFaultType::SPEED_DEGRADE: return "SPEED_DEGRADE";
        case GradualFaultType::BATTERY_DRAIN: return "BATTERY_DRAIN";
        case GradualFaultType::POSE_NOISE: return "POSE_NOISE";
        case GradualFaultType::STALL: return "STALL";
    }
    return "UNKNOWN";
}

std::optional<GradualFaultType> gradual_fault_from(const std::string& s) {
    if (s == "SPEED_DEGRADE") return GradualFaultType::SPEED_DEGRADE;
    if (s == "BATTERY_DRAIN") return GradualFaultType::BATTERY_DRAIN;
    if (s == "POSE_NOISE") return GradualFaultType::POSE_NOISE;
    if (s == "STALL") return GradualFaultType::STALL;
    return std::nullopt;
}

GradualFault make_gradual_fault(GradualFaultType type, const Params& params) {
    GradualFault f;
    f.type = type;
    f.ramp_sec = param_double(params, "ramp_sec", 0.0);
    f.duration_sec = param_double(params, "duration_sec", 0.0);
    if (f.ramp_sec < 0) throw std::invalid_argument("ramp_sec must be >= 0");
    switch (type) {
        case GradualFaultType::SPEED_DEGRADE:
            f.factor = param_double(params, "factor", 0.6);
            if (!(f.factor > 0 && f.factor <= 1)) throw std::invalid_argument("SPEED_DEGRADE factor must be in (0, 1]");
            break;
        case GradualFaultType::BATTERY_DRAIN:
            f.factor = param_double(params, "factor", 3.0);
            if (!(f.factor >= 1 && f.factor <= 20)) throw std::invalid_argument("BATTERY_DRAIN factor must be in [1, 20]");
            break;
        case GradualFaultType::POSE_NOISE:
            f.sigma = param_double(params, "sigma", 0.3);
            if (!(f.sigma >= 0 && f.sigma <= 5)) throw std::invalid_argument("POSE_NOISE sigma must be in [0, 5] m");
            break;
        case GradualFaultType::STALL:
            f.prob = param_double(params, "prob", 0.1);
            f.stall_sec = param_double(params, "stall_sec", 2.0);
            if (!(f.prob >= 0 && f.prob <= 1)) throw std::invalid_argument("STALL prob must be in [0, 1]");
            if (!(f.stall_sec > 0)) throw std::invalid_argument("STALL stall_sec must be > 0");
            break;
    }
    return f;
}

void FaultInjector::inject(GradualFault f) {
    std::erase_if(active, [&](const GradualFault& a) { return a.type == f.type; });
    if (f.type == GradualFaultType::STALL) stall_left_ = 0.0;
    active.push_back(f);
}

std::vector<std::string> FaultInjector::clear(const std::string& fault) {
    std::vector<std::string> cleared;
    std::erase_if(active, [&](const GradualFault& a) {
        if (!fault.empty() && to_string(a.type) != fault) return false;
        cleared.push_back(to_string(a.type));
        return true;
    });
    if (!find(GradualFaultType::STALL)) stall_left_ = 0.0;
    return cleared;
}

std::vector<std::string> FaultInjector::tick(double dt, bool moving, std::mt19937& rng) {
    std::vector<std::string> ended;
    for (auto& f : active) f.elapsed += dt;
    std::erase_if(active, [&](const GradualFault& f) {
        if (!f.expired()) return false;
        ended.push_back(to_string(f.type));
        return true;
    });
    if (const GradualFault* s = find(GradualFaultType::STALL)) {
        if (stall_left_ > 0) {
            stall_left_ = std::max(0.0, stall_left_ - dt);
        } else if (moving) {
            // 초당 확률 p -> 이번 tick 확률 1 - (1-p)^dt. 램프 동안은 확률을 키워 간다
            const double p = s->prob * s->level();
            std::uniform_real_distribution<double> u(0.0, 1.0);
            if (p > 0 && u(rng) < 1.0 - std::pow(1.0 - std::min(p, 0.999999), dt)) stall_left_ = s->stall_sec;
        }
    } else {
        stall_left_ = 0.0;
    }
    return ended;
}

const GradualFault* FaultInjector::find(GradualFaultType t) const {
    for (auto& f : active)
        if (f.type == t) return &f;
    return nullptr;
}

double FaultInjector::speed_factor() const {
    const GradualFault* f = find(GradualFaultType::SPEED_DEGRADE);
    return f ? 1.0 + (f->factor - 1.0) * f->level() : 1.0;
}

double FaultInjector::drain_factor() const {
    const GradualFault* f = find(GradualFaultType::BATTERY_DRAIN);
    return f ? 1.0 + (f->factor - 1.0) * f->level() : 1.0;
}

double FaultInjector::pose_sigma() const {
    const GradualFault* f = find(GradualFaultType::POSE_NOISE);
    return f ? f->sigma * f->level() : 0.0;
}

std::string FaultInjector::label() const {
    std::string s;
    for (auto& f : active) {
        if (!s.empty()) s += "+";
        s += to_string(f.type);
    }
    return s;
}

}  // namespace fms
