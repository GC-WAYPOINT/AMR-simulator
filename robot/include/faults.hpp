// 점진 장애 주입 (SIM-10, 설계서 표 3.7 · 부록 A.7). AI-3 이상 탐지의 학습·평가용으로, 로봇이 서서히 나빠지는 상황을 만든다.
// INJECT_FAULT 의 fault 가 아래 유형이면 여기서 처리하고, 그 밖의 문자열은 예전처럼 즉시 FATAL 오류가 된다 (executor).
//
//   SPEED_DEGRADE  최고 속도를 ramp_sec 에 걸쳐 factor 배로 낮춘다 (factor 0.5~0.8 권장)
//   BATTERY_DRAIN  배터리 소모율을 ramp_sec 에 걸쳐 factor 배로 높인다 (factor 2~4 권장)
//   POSE_NOISE     State 로 보고하는 위치에 가우시안 잡음 σ = sigma m 를 더한다 (주행 제어·참 자세는 그대로)
//   STALL          움직이는 중 초당 prob 확률로 stall_sec 동안 멈춘다 (상태는 MOVING 그대로)
//
// 공통 params: duration_sec (0 이하 = CLEAR_FAULT 까지 계속), ramp_sec (0 = 바로 최대).
// 상태(state)와 errors[] 는 바꾸지 않는다 — 진행 중인 점진 장애를 보고하면 AI-3 가 정답을 미리 보게 된다 (설계서 8.4).
// 주입·해제 시각은 로그와 기록 파일(--record 의 fault 열)에 남기고, 라벨의 원본은 FMS 의 FAULT_INJECTED/FAULT_CLEARED 이벤트다.
#pragma once

#include <algorithm>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "schemas.hpp"

namespace fms {

enum class GradualFaultType { SPEED_DEGRADE, BATTERY_DRAIN, POSE_NOISE, STALL };

std::string to_string(GradualFaultType t);
// 점진 유형 이름이면 그 값, 아니면 nullopt (그 밖의 문자열은 FATAL 주입 대상)
std::optional<GradualFaultType> gradual_fault_from(const std::string& s);

struct GradualFault {
    GradualFaultType type;
    double factor = 1.0;        // SPEED_DEGRADE: 속도 배율, BATTERY_DRAIN: 소모 배율
    double sigma = 0.0;         // POSE_NOISE: 위치 잡음 표준편차 (m)
    double prob = 0.0;          // STALL: 움직이는 중 초당 멈출 확률
    double stall_sec = 2.0;     // STALL: 한 번 멈추는 시간
    double ramp_sec = 0.0;      // 0 이면 바로 최대
    double duration_sec = 0.0;  // 0 이하 = 해제할 때까지
    double elapsed = 0.0;

    // 0~1: 램프 진행률
    double level() const { return ramp_sec > 0 ? std::min(1.0, elapsed / ramp_sec) : 1.0; }
    bool expired() const { return duration_sec > 0 && elapsed >= duration_sec; }
};

// params 를 검사해 GradualFault 를 만든다. 값이 범위를 벗어나면 std::invalid_argument
GradualFault make_gradual_fault(GradualFaultType type, const Params& params);

class FaultInjector {
public:
    std::vector<GradualFault> active;  // 유형마다 최대 1개 (같은 유형을 다시 넣으면 바꾼다)

    void inject(GradualFault f);
    // fault 가 비어 있으면 전부. 해제한 유형 이름 목록을 돌려준다
    std::vector<std::string> clear(const std::string& fault = "");
    // 시간을 진행하고 duration 이 끝난 것을 지운다. 끝난 유형 이름 목록을 돌려준다
    std::vector<std::string> tick(double dt, bool moving, std::mt19937& rng);

    double speed_factor() const;   // 1 = 정상
    double drain_factor() const;   // 1 = 정상
    double pose_sigma() const;     // 0 = 정상
    bool stalled() const { return stall_left_ > 0; }
    // 기록용 "SPEED_DEGRADE+STALL" (없으면 빈 문자열)
    std::string label() const;

private:
    const GradualFault* find(GradualFaultType t) const;
    double stall_left_ = 0.0;
};

}  // namespace fms
