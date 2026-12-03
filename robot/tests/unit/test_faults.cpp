// 점진 장애(faults.hpp, SIM-10)와 executor 의 원격 비상정지(SIM-09)·오류 보고(SIM-19). 맵 없이 OrderExecutor 를 만들어 본다.
#include <cmath>
#include <random>

#include "check.hpp"
#include "executor.hpp"
#include "faults.hpp"

using namespace fms;

namespace {

bool near(double a, double b, double eps = 1e-9) { return std::abs(a - b) <= eps; }

// main 처럼 시작 자세에서 위치를 아는 상태(LOCALIZED)로 만든다
std::unique_ptr<OrderExecutor> make_exec() {
    auto ex = std::make_unique<OrderExecutor>("AMR-T", 1.0, 1.0, 0.0, 1.0, 0.5, BatterySim(80.0), nullptr, 0.5, 0.7,
                                              DynamicObstacleField(), 3.0);
    ex->force_relocalize(1.0, 1.0, 0.0);
    return ex;
}

InstantAction instant(InstantActionType t, Params p = {}) {
    InstantAction a;
    a.action_id = "IA-1";
    a.action_type = t;
    a.params = std::move(p);
    return a;
}

Order simple_order(const std::string& id) {
    Order o;
    o.order_id = id;
    OrderNode n;
    n.node_id = "n1";
    n.sequence_id = 0;
    n.released = true;
    n.position = Pose{2.0, 1.0, 0.0};
    o.nodes.push_back(n);
    return o;
}

// 주의: s 는 호출자가 들고 있어야 한다 (임시 State 에 쓰면 포인터가 바로 무효가 된다)
const ErrorInfo* find_error(const State& s, const std::string& type) {
    for (auto& e : s.errors)
        if (e.error_type == type) return &e;
    return nullptr;
}

}  // namespace

TEST(fault_names_and_params) {
    CHECK(gradual_fault_from("SPEED_DEGRADE") == GradualFaultType::SPEED_DEGRADE);
    CHECK(gradual_fault_from("STALL") == GradualFaultType::STALL);
    CHECK(!gradual_fault_from("MOTOR_FAULT"));  // 점진 유형이 아니면 FATAL 주입 대상
    bool threw = false;
    try { make_gradual_fault(GradualFaultType::SPEED_DEGRADE, Params{{"factor", 1.5}}); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
    threw = false;
    try { make_gradual_fault(GradualFaultType::STALL, Params{{"prob", -0.1}}); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
}

TEST(fault_ramp_duration_and_clear) {
    FaultInjector fi;
    std::mt19937 rng(1);
    fi.inject(make_gradual_fault(GradualFaultType::SPEED_DEGRADE,
                                 Params{{"factor", 0.6}, {"ramp_sec", 10.0}, {"duration_sec", 20.0}}));
    CHECK(near(fi.speed_factor(), 1.0));
    fi.tick(5.0, true, rng);
    CHECK(near(fi.speed_factor(), 0.8));               // 램프 절반
    fi.tick(5.0, true, rng);
    CHECK(near(fi.speed_factor(), 0.6));
    fi.inject(make_gradual_fault(GradualFaultType::BATTERY_DRAIN, Params{{"factor", 3.0}}));
    CHECK(near(fi.drain_factor(), 3.0));               // ramp 0 = 바로 최대
    CHECK(fi.label() == "SPEED_DEGRADE+BATTERY_DRAIN");
    auto ended = fi.tick(10.0, true, rng);             // SPEED_DEGRADE duration 20 s 끝
    CHECK(ended.size() == 1 && ended[0] == "SPEED_DEGRADE");
    CHECK(near(fi.speed_factor(), 1.0));
    auto cleared = fi.clear("BATTERY_DRAIN");
    CHECK(cleared.size() == 1);
    CHECK(near(fi.drain_factor(), 1.0));
    CHECK(fi.active.empty());
}

TEST(fault_stall_only_while_moving) {
    FaultInjector fi;
    std::mt19937 rng(7);
    fi.inject(make_gradual_fault(GradualFaultType::STALL, Params{{"prob", 1.0}, {"stall_sec", 1.0}}));
    for (int i = 0; i < 20; ++i) fi.tick(0.05, false, rng);
    CHECK(!fi.stalled());                              // 서 있으면 멈출 일이 없다
    fi.tick(0.05, true, rng);
    CHECK(fi.stalled());                               // prob 1 이면 곧바로
    for (int i = 0; i < 21; ++i) fi.tick(0.05, false, rng);
    CHECK(!fi.stalled());                              // stall_sec 지나면 풀린다
}

TEST(battery_fault_factor_scales_drain) {
    BatterySim b(80.0, 0.01, 0.05, 1.0, 1.0);
    const double base = b.drain_rate(1.0);
    b.fault_factor = 3.0;
    CHECK(near(b.drain_rate(1.0), 3.0 * base));
}

TEST(exec_remote_estop_keeps_order) {
    auto exp = make_exec();
    auto& ex = *exp;
    CHECK(ex.accept_order(simple_order("o1")));
    ex.handle_instant(instant(InstantActionType::EMERGENCY_STOP, Params{{"reason", "test"}}));
    CHECK(ex.state() == RobotState::EMERGENCY);
    CHECK(ex.order_id() && *ex.order_id() == "o1");   // 오더는 지우지 않는다
    ex.handle_instant(instant(InstantActionType::RELEASE_ESTOP));
    CHECK(ex.state() != RobotState::EMERGENCY);
    CHECK(!ex.estop_latched());
    CHECK(ex.order_id() && *ex.order_id() == "o1");
}

TEST(exec_order_rejected_warning) {
    auto exp = make_exec();
    auto& ex = *exp;
    ex.pause(PauseSource::FMS);
    CHECK(!ex.accept_order(simple_order("o1")));
    State s = ex.build_state(1, 0.0);
    const ErrorInfo* e = find_error(s, "ORDER_REJECTED");
    CHECK(e != nullptr && e->level == ErrorLevel::WARNING);
    CHECK(e && e->description.find("o1") != std::string::npos);
    ex.resume(PauseSource::FMS);
    CHECK(ex.accept_order(simple_order("o2")));        // 다음 오더를 받으면 지운다
    CHECK(find_error(ex.build_state(2, 0.0), "ORDER_REJECTED") == nullptr);
}

TEST(exec_map_sync_failed_warning) {
    auto exp = make_exec();
    auto& ex = *exp;
    ex.report_map_sync_failed("m1", "v2", "curl failed");
    State s = ex.build_state(1, 0.0);
    const ErrorInfo* e = find_error(s, "MAP_SYNC_FAILED");
    CHECK(e != nullptr && e->level == ErrorLevel::WARNING);
    CHECK(ex.can_accept_job());                         // WARNING 이라 작업은 받는다
    ex.set_map(nullptr, "m1", "v3");                    // 새 맵으로 바뀌면 지운다
    CHECK(find_error(ex.build_state(2, 0.0), "MAP_SYNC_FAILED") == nullptr);
}

TEST(exec_battery_depleted_fatal) {
    auto exp = make_exec();
    auto& ex = *exp;
    ex.battery.charge = 0.0;
    ex.tick(0.05);
    State s = ex.build_state(1, 0.0);
    const ErrorInfo* e = find_error(s, "BATTERY_DEPLETED");
    CHECK(e != nullptr && e->level == ErrorLevel::FATAL);
    CHECK(ex.state() == RobotState::ERROR);
}

TEST(exec_gradual_fault_not_reported_as_error) {
    auto exp = make_exec();
    auto& ex = *exp;
    ex.handle_instant(instant(InstantActionType::INJECT_FAULT, Params{{"fault", "POSE_NOISE"}, {"sigma", 0.5}}));
    ex.tick(0.05);
    State s = ex.build_state(1, 0.0);
    CHECK(s.errors.empty());                            // 점진 장애는 errors[] 에 넣지 않는다
    CHECK(s.state != RobotState::ERROR);
    CHECK(std::hypot(s.pose.x - 1.0, s.pose.y - 1.0) > 1e-4);  // 보고 위치에만 잡음
    ex.handle_instant(instant(InstantActionType::CLEAR_FAULT));
    ex.tick(0.05);
    s = ex.build_state(2, 0.0);
    CHECK(std::hypot(s.pose.x - 1.0, s.pose.y - 1.0) < 0.01);
    // 점진 유형이 아닌 이름은 예전처럼 즉시 FATAL
    ex.handle_instant(instant(InstantActionType::INJECT_FAULT, Params{{"fault", "MOTOR_FAULT"}}));
    CHECK(ex.state() == RobotState::ERROR);
}
