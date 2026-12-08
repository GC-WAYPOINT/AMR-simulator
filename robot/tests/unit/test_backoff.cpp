// 안전 영역 후진 (--safety-margin, --backoff-distance): 회전 직사각형 겹침 판정과 executor 동작. 맵 없이 본다.
#include <cmath>

#include "check.hpp"
#include "executor.hpp"
#include "safety_zone.hpp"

using namespace fms;

namespace {

// 폭 0.5, 길이 0.7 로봇이 (1, 1) 에서 +x 를 본다
std::unique_ptr<OrderExecutor> make_exec() {
    auto ex = std::make_unique<OrderExecutor>("AMR-T", 1.0, 1.0, 0.0, 1.0, 0.5, BatterySim(80.0), nullptr, 0.5, 0.7,
                                              DynamicObstacleField(), 3.0);
    ex->force_relocalize(1.0, 1.0, 0.0);
    return ex;
}

Order forward_order() {
    Order o;
    o.order_id = "o1";
    OrderNode n;
    n.node_id = "n1";
    n.sequence_id = 0;
    n.released = true;
    n.position = Pose{4.0, 1.0, 0.0};
    o.nodes.push_back(n);
    return o;
}

PeerRobot peer(double x, double y, double theta) {
    PeerRobot p;
    p.id = "AMR-P";
    p.x = x; p.y = y; p.theta = theta;
    p.width = 0.5; p.length = 0.7;
    return p;
}

void run(OrderExecutor& ex, const std::vector<PeerRobot>& peers, double seconds) {
    for (double t = 0; t < seconds; t += 0.05) {
        ex.sync_world({}, peers);
        ex.tick(0.05);
    }
}

}  // namespace

TEST(safety_boxes_overlap_rotated) {
    const OrientedBox a{0, 0, 0, 0.8, 0.6};
    CHECK(boxes_overlap(a, OrientedBox{0.75, 0, 0, 0.7, 0.5}));    // 앞 변끼리 0.4 + 0.35 = 0.75: 맞닿음
    CHECK(!boxes_overlap(a, OrientedBox{0.76, 0, 0, 0.7, 0.5}));
    // 모서리 앞을 비스듬히 지나는 막대: 축 정렬 경계 상자(x 0.27~, y 0.22~)로는 겹치지만 실제로는 떨어져 있다
    CHECK(!boxes_overlap(a, OrientedBox{0.5, 0.45, -M_PI / 4, 0.6, 0.05}));
    CHECK(boxes_overlap(a, OrientedBox{0.5, 0.35, M_PI / 4, 0.4, 0.1}));
    CHECK(point_ahead(a, 0.1, 5.0));
    CHECK(!point_ahead(a, -0.1, 5.0));
}

TEST(backoff_when_robot_enters_safety_zone_ahead) {
    auto exp = make_exec();
    auto& ex = *exp;
    CHECK(ex.accept_order(forward_order()));
    // 앞 변 1.35, 안전 영역 앞 변 1.40. 마주 선 로봇의 뒤 변 1.38 -> 몸체는 안 닿았지만 안전 영역 안
    run(ex, {peer(1.73, 1.0, M_PI)}, 2.2);
    const State s = ex.build_state(1, 0.0);
    CHECK(s.pose.x < 0.8);                 // 약 0.3 m 물러났다
    CHECK(s.pose.x > 0.6);
    CHECK(std::abs(s.pose.y - 1.0) < 0.02);
    CHECK(std::abs(s.pose.theta) < 0.05);  // 방향은 그대로 (직선 후진)
    CHECK(s.errors.empty());
    // 다시 계획해 다가가도 길이 막혀 있으니 안전 영역 밖에서 선다 (후진을 되풀이하지 않는다)
    run(ex, {peer(1.73, 1.0, M_PI)}, 4.0);
    const State s2 = ex.build_state(2, 0.0);
    CHECK(s2.pose.x < 0.95);
    CHECK(s2.sub_state && *s2.sub_state == BusySubState::WAITING);
}

TEST(no_backoff_when_disabled_or_obstacle_outside_zone) {
    {
        auto exp = make_exec();
        auto& ex = *exp;
        ex.safety_margin = 0.0;
        CHECK(ex.accept_order(forward_order()));
        run(ex, {peer(1.73, 1.0, M_PI)}, 1.0);
        CHECK(ex.build_state(1, 0.0).pose.x >= 0.99);   // 끄면 물러나지 않는다
    }
    {
        auto exp = make_exec();
        auto& ex = *exp;
        CHECK(ex.accept_order(forward_order()));
        // 옆으로 비켜 선 로봇 (옆 변 사이 0.1 m): 안전 영역(0.05) 밖
        run(ex, {peer(1.0, 1.6, 0.0)}, 0.5);
        CHECK(ex.build_state(1, 0.0).pose.x >= 0.99);
    }
}

TEST(no_backoff_into_robot_behind) {
    auto exp = make_exec();
    auto& ex = *exp;
    CHECK(ex.accept_order(forward_order()));
    PeerRobot behind = peer(0.27, 1.0, 0.0);   // 뒤 변 0.65 바로 뒤 (앞 변 0.62): 이미 뒤가 막혔다
    behind.id = "AMR-B";
    run(ex, {peer(1.73, 1.0, M_PI), behind}, 1.0);
    CHECK(ex.build_state(1, 0.0).pose.x >= 0.95);
}

TEST(yield_head_on_higher_id_retreats_along_trail) {
    auto exp = make_exec();
    auto& ex = *exp;
    Order o = forward_order();
    o.nodes[0].position = Pose{9.0, 1.0, 0.0};
    CHECK(ex.accept_order(o));
    run(ex, {}, 4.0);                                   // 빈 길을 달려 지나온 길(trail)을 남긴다
    const double x0 = ex.build_state(1, 0.0).pose.x;
    CHECK(x0 > 2.0);
    PeerRobot p = peer(x0 + 3.0, 1.0, M_PI);            // 마주 보고 선 로봇 (AMR-P < AMR-T: 내가 양보한다)
    run(ex, {p}, 4.0);
    const double held = ex.build_state(2, 0.0).pose.x;  // 막혀서 섰다
    run(ex, {p}, 12.0);                                 // 6 초 넘게 막히면 지나온 길로 물러난다
    const State s = ex.build_state(3, 0.0);
    CHECK(s.pose.x < held - 1.0);
    CHECK(s.errors.empty());
    run(ex, {}, 25.0);                                  // 상대가 사라지면 다시 계획해 목적지까지 간다
    const State done = ex.build_state(4, 0.0);
    CHECK(std::abs(done.pose.x - 9.0) < 0.1);
    CHECK(!done.order_id || done.order_id->empty() || done.state == RobotState::IDLE);
}

TEST(yield_lower_id_waits_in_place) {
    auto ex = std::make_unique<OrderExecutor>("AMR-A", 1.0, 1.0, 0.0, 1.0, 0.5, BatterySim(80.0), nullptr, 0.5, 0.7,
                                              DynamicObstacleField(), 3.0);
    ex->force_relocalize(1.0, 1.0, 0.0);
    Order o = forward_order();
    o.nodes[0].position = Pose{9.0, 1.0, 0.0};
    CHECK(ex->accept_order(o));
    run(*ex, {}, 4.0);
    const double x0 = ex->build_state(1, 0.0).pose.x;
    PeerRobot p = peer(x0 + 3.0, 1.0, M_PI);            // AMR-P > AMR-A: 상대가 양보해야 한다
    run(*ex, {p}, 4.0);
    const double held = ex->build_state(2, 0.0).pose.x;
    run(*ex, {p}, 12.0);
    CHECK(std::abs(ex->build_state(3, 0.0).pose.x - held) < 0.1);
}

namespace {
// 내 경로를 직각으로 가로지르는 로봇을 dt 마다 진행시키며 돌린다. 몸체가 겹친 적이 있으면 true
bool run_crossing(OrderExecutor& ex, PeerRobot& p, double seconds, double& min_gap) {
    bool touched = false;
    for (double t = 0; t < seconds; t += 0.05) {
        ex.sync_world({}, {p});
        ex.tick(0.05);
        p.x += p.v * 0.05 * std::cos(p.theta);
        p.y += p.v * 0.05 * std::sin(p.theta);
        const State s = ex.build_state(1, 0.0);
        const OrientedBox me{s.pose.x, s.pose.y, s.pose.theta, 0.7, 0.5};
        if (boxes_overlap(me, OrientedBox{p.x, p.y, p.theta, p.length, p.width})) touched = true;
        min_gap = std::min(min_gap, std::hypot(p.x - s.pose.x, p.y - s.pose.y));
    }
    return touched;
}
}  // namespace

TEST(closing_guard_higher_id_holds_for_crossing_robot) {
    auto exp = make_exec();   // AMR-T
    auto& ex = *exp;
    Order o = forward_order();
    o.nodes[0].position = Pose{12.0, 1.0, 0.0};
    CHECK(ex.accept_order(o));
    run(ex, {}, 3.0);
    const double x0 = ex.build_state(1, 0.0).pose.x;
    PeerRobot p = peer(x0 + 3.0, 4.0, -M_PI / 2);   // 3 초 뒤 교차점에서 만난다. AMR-P < AMR-T: 내가 선다
    p.v = 1.0;
    double gap = 1e9;
    CHECK(!run_crossing(ex, p, 10.0, gap));
    CHECK(gap > 0.7);
    run(ex, {}, 15.0);
    CHECK(std::abs(ex.build_state(2, 0.0).pose.x - 12.0) < 0.1);
}
