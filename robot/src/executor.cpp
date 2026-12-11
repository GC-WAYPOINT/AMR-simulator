#include "executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "log.hpp"
#include "map_sync.hpp"
#include "planner.hpp"

namespace fms {

namespace {

double _SENSOR_HYSTERESIS_MARGIN = 0.5;
double _GLOBAL_REPLAN_RETRY = 1.0;  // 로컬 우회 실패 시 구간 전체 재계획 재시도 간격 (s)
double _STRAIGHT_SPEED = 0.2;  // m/s, STRAIGHT/DOCK/PARK 의 params.speed 기본값

// Liang-Barsky: 선분 a->b 가 사각형 [rx0,rx1]x[ry0,ry1] 과 겹치는가.
// planner.plan_path 와 같은 기준(사각형+robot_width/2 팽창)으로 막힘을 판정해야
// executor.py 에서 겪었던 "회피 경로 생성됐지만 계속 막힘 오판" 버그를 피한다.
bool segment_intersects_rect(double ax, double ay, double bx, double by, double rx0, double ry0,
                              double rx1, double ry1) {
    double dx = bx - ax, dy = by - ay;
    double t0 = 0.0, t1 = 1.0;
    double ps[4] = {-dx, dx, -dy, dy};
    double qs[4] = {ax - rx0, rx1 - ax, ay - ry0, ry1 - ay};
    for (int i = 0; i < 4; ++i) {
        double p = ps[i], q = qs[i];
        if (p == 0) {
            if (q < 0) return false;
            continue;
        }
        double t = q / p;
        if (p < 0) {
            if (t > t1) return false;
            t0 = std::max(t0, t);
        } else {
            if (t < t0) return false;
            t1 = std::min(t1, t);
        }
    }
    return t0 <= t1;
}

constexpr double kMaxTickDt = 0.1;  // s
// 이 속도(m/s)보다 빠르게 가는 중에 장애물이 몸체와 겹치면 충돌로 본다. 그보다 느리면(서 있으면) 장애물이 와서 닿은 것이다
constexpr double kContactMovingSpeed = 0.05;
constexpr double kBackoffCooldown = 1.0;  // 후진을 마치거나 못 한 뒤 안전 영역을 다시 보기까지 (s)
constexpr double kBackoffStep = 0.05;     // 후진 거리를 이 간격으로 늘려 가며 뒤를 확인한다 (m)
constexpr double kPredictMinSpeed = 0.1;
constexpr double kDockContactReach = 0.08;  // 도킹 진입 중 벽에 닿아도 접점으로 칠 목표까지 거리 (m)
constexpr double kClosingMinSpeed = 0.3;   // 접근 예측: 서 있을 때 가정하는 출발 속도 (m/s)
constexpr double kClosingBuffer = 0.1;     // 접근 예측: 안전 영역에 더하는 여유 (m)
constexpr double kClosingStep = 0.1;       // 접근 예측 시간 간격 (s)
constexpr double kClosingImminent = 1.0;   // 이보다 빨리 닿으면 ID 와 상관없이 둘 다 선다 (s)
constexpr double kTrailSpacing = 0.3;       // 지나온 길 기록 간격 (m)
constexpr size_t kTrailMax = 60;            // 지나온 길 기록 개수 (약 18 m)
constexpr double kYieldPeerRange = 3.0;     // 이 거리 안에서 마주 선 로봇만 양보 대상으로 본다 (m)
constexpr double kYieldPeerStill = 0.05;    // 상대가 이보다 느리면 서 있는 것으로 본다 (m/s)
constexpr double kYieldPeerMoving = 0.1;    // 상대가 이보다 빠르면 움직이기 시작한 것으로 본다 (m/s)
constexpr double kYieldPeerMoved = 0.5;     // 상대가 양보 시작 자리에서 이만큼 벗어나면 움직인 것으로 본다 (m)
constexpr double kYieldMinRetreat = 0.8;    // 이보다 덜 물러날 수 있으면 양보하지 않는다 (m)
constexpr double kYieldHold = 8.0;          // 물러난 뒤 상대가 안 움직이면 이만큼 기다렸다가 더 물러난다 (s)
constexpr double kYieldAfterPeerMoved = 3.0;  // 상대가 움직이고 이만큼 지나면 다시 계획한다 (s)
constexpr double kYieldCooldown = 10.0;     // 양보를 마치거나 못 한 뒤 다시 양보를 판단하기까지 (s)   // 이보다 느린 로봇은 이동 예측 장애물을 만들지 않는다 (EXT-09)

}  // namespace

OrderExecutor::OrderExecutor(std::string robot_id_, double start_x, double start_y, double start_theta,
                              double max_velocity, double max_acceleration, BatterySim battery_,
                              const MapModel* map_model, double robot_width_, double robot_length_,
                              DynamicObstacleField obstacle_field_, double sensor_range_)
    : robot_id(std::move(robot_id_)), robot_width(robot_width_), robot_length(robot_length_),
      obstacle_field(std::move(obstacle_field_)), sensor_range(sensor_range_),
      physics(std::make_unique<PhysicsWorld>(RobotSpec{robot_width_, robot_length_}, start_x, start_y, start_theta)),
      kinematics(start_x, start_y, start_theta, max_velocity, max_acceleration, max_acceleration),
      battery(std::move(battery_)), map(map_model) {
    kinematics.attach_physics(physics.get());
    physics->set_map(map);
    if (map) chargers_ = load_chargers(map->base_dir);
}

void OrderExecutor::apply_robot_geometry(double friction, double mass) {
    RobotSpec spec = physics->spec();
    spec.width = robot_width;
    spec.length = robot_length;
    if (friction > 0) spec.friction = friction;
    if (mass > 0) spec.mass = mass;
    physics->set_spec(spec);
}

bool OrderExecutor::motion_inhibited() const {
    return estop_latched_ || paused_ || mode_ == OperatingMode::MANUAL || base_state_ == RobotState::ERROR ||
           localization_ != LocalizationState::LOCALIZED || (battery.charge <= 0.0 && !battery.charging);
}

bool OrderExecutor::can_accept_job() const {
    if (state() != RobotState::IDLE || mode_ != OperatingMode::AUTO || paused_ || !order_id_.empty() ||
        localization_ != LocalizationState::LOCALIZED || (battery.charge <= 0.0 && !battery.charging))
        return false;
    for (auto& e : errors_)
        if (e.level == ErrorLevel::FATAL) return false;
    return true;
}

std::string OrderExecutor::press_start() {
    if (estop_latched_) {
        log::warning("[%s] start ignored: release the e-stop latch first", robot_id.c_str());
        return "release the e-stop latch first";
    }
    if (base_state_ == RobotState::ERROR) {
        reset_error();
        return "error cleared";
    }
    if (paused_) {
        resume(PauseSource::LOCAL);
        return "pause released";
    }
    pause(PauseSource::LOCAL);
    return "paused";
}

std::string OrderExecutor::press_stop() {
    if (order_id_.empty()) {
        log::debug("[%s] stop button: no active order", robot_id.c_str());
        return "no active order";
    }
    log::info("[%s] stop button: cancelling order %s", robot_id.c_str(), order_id_.c_str());
    clear_order();
    return "order cancelled";
}

void OrderExecutor::set_estop(bool latched) {
    if (latched == estop_latched_) return;
    estop_latched_ = latched;
    if (latched) {
        kinematics.emergency_stop();
        log::warning("[%s] e-stop latched -- stopping immediately (job %s kept)", robot_id.c_str(), order_id_.c_str());
    } else {
        log::info("[%s] e-stop latch released -- returning to %s", robot_id.c_str(), to_string(base_state_).c_str());
        resume_motion();
    }
}

bool OrderExecutor::toggle_estop() {
    set_estop(!estop_latched_);
    return estop_latched_;
}

void OrderExecutor::set_mode(OperatingMode m) {
    if (m == mode_) return;
    mode_ = m;
    if (m == OperatingMode::MANUAL) {
        kinematics.emergency_stop();
        log::info("[%s] switched to MANUAL -- motion stopped (job %s kept)", robot_id.c_str(), order_id_.c_str());
    } else {
        log::info("[%s] switched to AUTO -- replanning from current pose", robot_id.c_str());
        resume_motion();
    }
}

bool OrderExecutor::pause(PauseSource source) {
    if (paused_) return false;
    paused_ = true;
    pause_source_ = source;
    kinematics.emergency_stop();
    log::info("[%s] paused (%s)", robot_id.c_str(), to_string(source).c_str());
    return true;
}

bool OrderExecutor::resume(PauseSource by) {
    if (!paused_) return false;
    if (by == PauseSource::FMS && pause_source_ == PauseSource::LOCAL) {
        log::warning("[%s] rejecting FMS resume: pause was set locally", robot_id.c_str());
        return false;
    }
    paused_ = false;
    pause_source_ = std::nullopt;
    log::info("[%s] pause released (%s)", robot_id.c_str(), to_string(by).c_str());
    resume_motion();
    return true;
}

void OrderExecutor::reset_error() {
    errors_.clear();
    if (base_state_ == RobotState::ERROR) {
        set_base(RobotState::IDLE);
        resume_motion();
    }
}

void OrderExecutor::resume_motion() {
    if (motion_inhibited()) return;
    if (acting_) return;
    replan();
}

void OrderExecutor::set_map(const MapModel* new_map, std::string map_uid, std::string map_version) {
    // 다른 맵(층)이면 좌표계가 다르다 -> 위치를 다시 잡아야 한다. 같은 맵의 버전만 바뀐 거면 유지
    const bool other_map = map_uid != current_map_uid_;
    if (other_map) trail_.clear();
    map = new_map;
    physics->set_map(new_map);
    clearance_.reset();
    matcher_.reset();
    obstacle_memory.clear();  // 맵이 바뀌면 좌표계가 다르다
    nav_changed();
    chargers_ = new_map ? load_chargers(new_map->base_dir) : std::vector<Charger>{};
    std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "MAP_SYNC_FAILED"; });
    if (other_map && require_localization) set_unlocalized("map changed");
    current_map_uid_ = std::move(map_uid);
    current_map_version_ = std::move(map_version);
    log::info("[%s] map switched: uid=%s version=%s", robot_id.c_str(), current_map_uid_.c_str(),
              current_map_version_.c_str());
    // 정지 지점이 노드 사이일 수 있고 새 맵에 금지구역이 추가됐을 수 있으므로
    // 현재 위치 기준으로 A* 를 다시 돌린다 (EMERGENCY/PAUSE/MANUAL 이면 재개 시 자동).
    resume_motion();
}

void OrderExecutor::set_action_status(const std::string& id, ActionStatus st) {
    for (auto& [aid, s] : action_states_)
        if (aid == id) { s = st; return; }
    action_states_.push_back({id, st});
}

ActionStatus OrderExecutor::get_action_status(const std::string& id, ActionStatus def) const {
    for (auto& [aid, s] : action_states_)
        if (aid == id) return s;
    return def;
}

bool OrderExecutor::accept_order(const Order& order) {
    if (last_completed_ && order.order_id == last_completed_->first &&
        order.order_update_id <= last_completed_->second) {
        log::info("[%s] ignoring already-completed order: %s update %d", robot_id.c_str(), order.order_id.c_str(),
                  order.order_update_id);
        return false;
    }

    if (order_id_ == order.order_id && !order_id_.empty()) {
        if (order.order_update_id <= order_update_id_) {
            log::info("[%s] ignoring stale order: %s update %d <= %d", robot_id.c_str(),
                      order.order_id.c_str(), order.order_update_id, order_update_id_);
            return false;
        }
        return apply_order_update(order);
    }

    if (!can_accept_job()) {
        if (charge_hold())
            log::warning("[%s] docked: battery %.1f%% < min_charge %.1f%% -- not accepting jobs yet", robot_id.c_str(),
                         battery.charge, docked_->min_charge);
        char why[256];
        std::snprintf(why, sizeof why, "state=%s mode=%s paused=%d active=%s localization=%s", to_string(state()).c_str(),
                      to_string(mode_).c_str(), (int)paused_, order_id_.c_str(), to_string(localization_).c_str());
        reject_order(order, why);
        return false;
    }

    if (battery.charge < battery_critical) {
        // 위험 수준: 충전하러 가는 오더(DOCK 포함)만 받는다
        bool to_charger = std::any_of(order.nodes.begin(), order.nodes.end(), [](const OrderNode& n) {
            return n.action && n.action->action_type == ActionType::DOCK;
        });
        if (!to_charger) {
            char why[128];
            std::snprintf(why, sizeof why, "battery %.1f%% < %.1f%% -- only DOCK orders accepted", battery.charge,
                          battery_critical);
            reject_order(order, why);
            return false;
        }
    }

    std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "ORDER_REJECTED"; });
    order_id_ = order.order_id;
    order_update_id_ = order.order_update_id;
    nodes_ = order.nodes;
    current_index_ = 0;
    nav_changed();
    action_states_.clear();
    for (auto& n : nodes_)
        if (n.action) set_action_status(n.action->action_id, ActionStatus::WAITING);
    acting_ = std::nullopt;

    int released_count = 0;
    for (auto& n : nodes_) if (n.released) ++released_count;
    log::info("[%s] order received %s update=%d, %zu nodes (%d released)", robot_id.c_str(),
              order.order_id.c_str(), order.order_update_id, nodes_.size(), released_count);
    if (on_order_received) on_order_received();  // 경로계획(수 초 걸릴 수 있음) 전에 수신을 알린다
    replan();
    return true;
}

bool OrderExecutor::apply_order_update(const Order& order) {
    // VDA 5050: 갱신은 이미 지나온 노드를 바꾸거나 지울 수 없다. 두 형태를 받는다 (QA D-05)
    //  (a) 처음부터 전체 목록: 지나온 노드가 같은 node_id·sequence_id 로 그대로 있다 (FMS 교통 허가 확장)
    //  (b) 이어 붙이기: 첫 노드가 마지막으로 지나온 노드다 -> 지나온 앞부분 + 새 목록
    // 어느 쪽도 아니면 거절하고 기존 오더를 계속한다. 예전에는 그대로 받아 current_index_ 가 목록 끝을 넘어
    // 목적지에 가지 않은 채 오류 없이 오더를 끝냈다.
    auto same = [](const OrderNode& a, const OrderNode& b) {
        return a.node_id == b.node_id && a.sequence_id == b.sequence_id;
    };
    const int passed = std::min(current_index_, (int)nodes_.size());
    std::vector<OrderNode> merged;
    bool full = (int)order.nodes.size() > passed;
    for (int i = 0; full && i < passed; ++i)
        if (!same(order.nodes[i], nodes_[i])) full = false;
    if (full) {
        merged = order.nodes;
    } else if (passed > 0 && !order.nodes.empty() && same(order.nodes.front(), nodes_[passed - 1])) {
        merged.assign(nodes_.begin(), nodes_.begin() + (passed - 1));
        merged.insert(merged.end(), order.nodes.begin(), order.nodes.end());
    } else {
        char why[160];
        std::snprintf(why, sizeof why, "update does not continue the order: %zu nodes, %d already passed (last %s)",
                      order.nodes.size(), passed, passed > 0 ? nodes_[passed - 1].node_id.c_str() : "-");
        reject_order(order, why);
        return false;
    }
    std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "ORDER_REJECTED"; });
    size_t old_len = nodes_.size();
    order_update_id_ = order.order_update_id;
    nodes_ = std::move(merged);
    nav_changed();
    for (auto& n : nodes_) {
        if (!n.action) continue;
        bool known = std::any_of(action_states_.begin(), action_states_.end(),
                                  [&](auto& p) { return p.first == n.action->action_id; });
        if (!known) set_action_status(n.action->action_id, ActionStatus::WAITING);
    }

    if (on_order_received) on_order_received();
    if (!acting_) replan();

    int released_count = 0;
    for (auto& n : nodes_) if (n.released) ++released_count;
    log::info("[%s] order updated %s update=%d, nodes %zu -> %zu (%d released)", robot_id.c_str(),
              order.order_id.c_str(), order.order_update_id, old_len, nodes_.size(), released_count);
    return true;
}

void OrderExecutor::handle_instant(const InstantAction& action) {
    switch (action.action_type) {
        case InstantActionType::CANCEL_ORDER:
            log::info("[%s] order cancelled: %s", robot_id.c_str(), order_id_.c_str());
            clear_order();
            break;
        case InstantActionType::PAUSE:
            pause(PauseSource::FMS);
            break;
        case InstantActionType::RESUME:
            resume(PauseSource::FMS);
            break;
        case InstantActionType::RESET_ERROR:
            log::info("[%s] error reset", robot_id.c_str());
            reset_error();
            break;
        case InstantActionType::SET_MAP: {
            std::string uid = action.get_string("map_id", "");
            std::string version = action.get_string("map_version", "");
            std::string url = action.get_string("url", "");
            if (uid.empty() || version.empty() || url.empty()) {
                log::warning("[%s] SET_MAP ignored: map_id/map_version/url required", robot_id.c_str());
                break;
            }
            log::info("[%s] SET_MAP received: map_id=%s version=%s url=%s", robot_id.c_str(),
                      uid.c_str(), version.c_str(), url.c_str());
            if (map_sync)
                map_sync->request(uid, version, url);  // 백그라운드 다운로드, tick 루프가 회수
            else
                log::warning("[%s] SET_MAP: map sync disabled (no cache configured)", robot_id.c_str());
            break;
        }
        case InstantActionType::INJECT_FAULT: {
            std::string fault = action.get_string("fault", "UNKNOWN_FAULT");
            if (auto type = gradual_fault_from(fault)) {
                // 점진 장애 (SIM-10): 상태·errors[] 는 그대로 두고 속도·소모·위치·정체를 서서히 바꾼다
                try {
                    GradualFault f = make_gradual_fault(*type, action.params);
                    log::warning("[%s] FAULT_INJECTED %s factor=%.2f sigma=%.2f prob=%.2f ramp=%.1fs duration=%.1fs (t=%.2f)",
                                 robot_id.c_str(), fault.c_str(), f.factor, f.sigma, f.prob, f.ramp_sec, f.duration_sec,
                                 sim_time_);
                    faults.inject(f);
                } catch (const std::invalid_argument& e) {
                    log::warning("[%s] INJECT_FAULT %s ignored: %s", robot_id.c_str(), fault.c_str(), e.what());
                }
                break;
            }
            log::warning("[%s] fault injected: %s (order %s aborted)", robot_id.c_str(), fault.c_str(), order_id_.c_str());
            ErrorInfo e; e.error_type = fault; e.level = ErrorLevel::FATAL; e.description = "injected fault";
            raise_fatal(e);
            break;
        }
        case InstantActionType::CLEAR_FAULT: {
            const std::string fault = action.get_string("fault", "");
            auto cleared = faults.clear(fault);
            for (auto& name : cleared) log::info("[%s] FAULT_CLEARED %s (t=%.2f)", robot_id.c_str(), name.c_str(), sim_time_);
            if (cleared.empty()) log::info("[%s] CLEAR_FAULT: no active fault%s%s", robot_id.c_str(), fault.empty() ? "" : " ", fault.c_str());
            if (!faults.pose_sigma()) pose_noise_x_ = pose_noise_y_ = 0.0;
            break;
        }
        case InstantActionType::EMERGENCY_STOP:
            // 원격 비상정지 (SIM-09): 제어판 E-STOP 과 같은 래치. 오더·예약은 지우지 않는다
            log::warning("[%s] remote EMERGENCY_STOP (%s)", robot_id.c_str(), action.get_string("reason", "").c_str());
            set_estop(true);
            break;
        case InstantActionType::RELEASE_ESTOP:
            // 해제하면 set_estop(false) -> resume_motion 이 현재 위치에서 다시 계획해 남은 노드를 이어 간다
            log::info("[%s] remote RELEASE_ESTOP (%s)", robot_id.c_str(), action.get_string("reason", "").c_str());
            set_estop(false);
            break;
        case InstantActionType::INJECT_OBSTACLE: {
            std::string oid = action.has("obstacle_id") ? action.get_string("obstacle_id", "") : action.action_id;
            double x = action.get_double("x", 0.0), y = action.get_double("y", 0.0);
            double width = action.get_double("width", 0.4), height = action.get_double("height", 0.4);
            obstacle_field.add_manual(oid, x, y, width, height);
            log::info("[%s] manual obstacle placed: %s (%.2f, %.2f) %.2fx%.2f", robot_id.c_str(), oid.c_str(), x, y,
                      width, height);
            break;
        }
        case InstantActionType::CLEAR_OBSTACLE: {
            if (action.has("obstacle_id")) {
                std::string oid = action.get_string("obstacle_id", "");
                obstacle_field.clear(oid);
                log::info("[%s] manual obstacle removed: %s", robot_id.c_str(), oid.c_str());
            } else {
                obstacle_field.clear();
                log::info("[%s] manual obstacles removed: all", robot_id.c_str());
            }
            break;
        }
        case InstantActionType::START_OBSTACLE_ZONE: {
            Zone zone{action.get_double("x_min", 0), action.get_double("y_min", 0),
                      action.get_double("x_max", 0), action.get_double("y_max", 0)};
            std::optional<std::pair<ZoneSide, ZoneSide>> sides;
            std::string sides_str = action.get_string("sides", "");
            if (!sides_str.empty()) {
                auto dash = sides_str.find('-');
                sides = std::make_pair(zone_side_from_char(sides_str[0]),
                                        zone_side_from_char(sides_str[dash + 1]));
            }
            obstacle_field.configure_zone(zone, sides, action.get_double("spawn_interval", 5.0),
                                           action.get_int("max_count", 3), action.get_double("width", 0.4),
                                           action.get_double("height", 0.4), action.get_double("speed", 0.5));
            log::info("[%s] obstacle zone started: zone=(%.2f,%.2f,%.2f,%.2f)", robot_id.c_str(), zone.x_min,
                      zone.y_min, zone.x_max, zone.y_max);
            break;
        }
        case InstantActionType::STOP_OBSTACLE_ZONE:
            obstacle_field.stop_zone();
            log::info("[%s] obstacle zone spawning stopped (existing obstacles kept)", robot_id.c_str());
            break;
        case InstantActionType::INIT_POSITION: {
            if (!action.has("x") || !action.has("y")) {
                log::warning("[%s] INIT_POSITION ignored: x/y required", robot_id.c_str());
                break;
            }
            std::string uid = action.get_string("map_id", "");
            if (!uid.empty() && uid != current_map_uid_) {
                // 맵 교체(SET_MAP 다운로드)보다 먼저 온 힌트: 이 맵 좌표가 아니다
                log::warning("[%s] INIT_POSITION ignored: hint is for map %s but current map is %s", robot_id.c_str(),
                             uid.c_str(), current_map_uid_.empty() ? "(none)" : current_map_uid_.c_str());
                break;
            }
            localize_hint(action.get_double("x", 0.0), action.get_double("y", 0.0), action.get_double("theta", 0.0));
            break;
        }
    }
}

void OrderExecutor::sync_world(const std::vector<WorldObstacle>& world, const std::vector<PeerRobot>& peers) {
    auto same_map = [&](const std::string& map_id) {
        return map_id.empty() || current_map_uid_.empty() || map_id == current_map_uid_;
    };
    std::vector<DynamicObstacle> items;
    for (auto& w : world) {
        if (!same_map(w.map_id)) continue;
        DynamicObstacle o;
        o.obstacle_id = "world:" + w.id;
        o.x = w.x; o.y = w.y; o.width = w.width; o.height = w.height;
        o.source = ObstacleSource::MANUAL;
        items.push_back(std::move(o));
    }
    obstacle_field.sync_external("world:", items);

    items.clear();
    peer_boxes_.clear();
    peer_speed_.clear();
    for (auto& p : peers) {
        if (p.id == robot_id || !same_map(p.map_id)) continue;
        peer_boxes_["robot:" + p.id] = OrientedBox{p.x, p.y, p.theta, p.length, p.width};
        peer_speed_["robot:" + p.id] = p.v;
        DynamicObstacle o;
        o.obstacle_id = "robot:" + p.id;
        o.x = p.x; o.y = p.y;
        // 감지/계획용 사각형 = 회전한 length x width 몸체의 축 정렬 경계 상자 (장애물 표현이 축 정렬 사각형뿐이라 보수적으로 잡는다)
        const double c = std::abs(std::cos(p.theta)), sn = std::abs(std::sin(p.theta));
        o.width = p.length * c + p.width * sn;
        o.height = p.length * sn + p.width * c;
        o.source = ObstacleSource::ROBOT;
        o.body_radius = body_disc_radius(p.width);  // 충돌 판정은 그 로봇의 물리 충돌 원판으로
        // 이동 예측 (EXT-09): 달리는 로봇이면 지금 속도로 predict_time 초 뒤 자리까지 쓸고 가는 몸체의 경계 상자를
        // 따로 둔다. 동시 직각 교차에서 상대의 지금 위치만 보면 1 초 전에야 우회를 시작해 충돌하던 한계를 줄인다.
        if (predict_time > 0 && std::abs(p.v) > kPredictMinSpeed) {
            const double reach = p.v * predict_time;
            const double ex = p.x + reach * std::cos(p.theta), ey = p.y + reach * std::sin(p.theta);
            DynamicObstacle q;
            q.obstacle_id = "robot:" + p.id + "~pred";
            const double x0 = std::min(p.x, ex) - o.width / 2, x1 = std::max(p.x, ex) + o.width / 2;
            const double y0 = std::min(p.y, ey) - o.height / 2, y1 = std::max(p.y, ey) + o.height / 2;
            q.x = (x0 + x1) / 2; q.y = (y0 + y1) / 2; q.width = x1 - x0; q.height = y1 - y0;
            q.source = ObstacleSource::ROBOT;
            q.predicted = true;
            items.push_back(std::move(q));
        }
        items.push_back(std::move(o));
    }
    obstacle_field.sync_external("robot:", items);
}

void OrderExecutor::tick(double dt) {
    // 경로계획 등으로 루프가 길게 막혔다 돌아오면 dt 가 크다 (A* 가 수백 ms 걸린다). 물리/궤적이 한 번에
    // 크게 움직이지 않도록 자른다. 막혀 있던 시간은 시뮬레이션에서 건너뛴다.
    dt = std::min(dt, kMaxTickDt);
    tick_logic(dt);
    sim_time_ += dt;
    if (recorder) record_sample(dt);
}

void OrderExecutor::record_sample(double dt) {
    RecordRow row;
    row.t = sim_time_;
    row.wall_time = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    row.state = to_string(state());
    if (sub_state_ && state() == RobotState::BUSY) row.sub_state = to_string(*sub_state_);
    row.order_id = order_id_;
    row.node_index = current_index_;
    if (straight_) row.action = "STRAIGHT_MOTION";
    if (acting_) row.action = to_string(acting_->action_type);
    row.w = physics->telemetry();
    row.battery = battery.charge;
    row.charging = battery.charging;
    row.detected_obstacles = (int)last_detected_.size();
    if (!errors_.empty()) row.error = errors_.front().error_type;
    row.fault = faults.label();
    recorder->write(row);
}

void OrderExecutor::tick_logic(double dt) {
    // 센서가 보는 거리 안에서 설 수 있는 속도로 제한한다: v^2 / (2 a) <= sensor_range - 0.5 (여유 20% 포함)
    kinematics.speed_cap = std::sqrt(2.0 * 0.8 * std::max(kinematics.max_deceleration, 1e-3) * std::max(0.0, sensor_range - 0.5));
    // 감속 구역(annotations.json type=slow) 안에서는 그 구역의 speed_limit 을 넘지 않는다.
    if (map) kinematics.speed_cap = std::min(kinematics.speed_cap, map->speed_limit_at(kinematics.x, kinematics.y));
    tick_localization(dt);
    tick_faults(dt);
    // 점진 장애 SPEED_DEGRADE: 최고 속도를 배율만큼 낮춘다 (정상이면 1)
    if (faults.speed_factor() < 1.0)
        kinematics.speed_cap = std::min(kinematics.speed_cap, kinematics.max_velocity * faults.speed_factor());
    check_battery();
    obstacle_field.tick(dt);
    // 장애물이 움직여서(또는 새로 놓여서) 몸체와 겹쳤는가. 달리는 중이면 충돌, 서 있었으면 로봇 잘못이 아니라 넘어간다.
    if (check_obstacle_contact(std::abs(physics->telemetry().v_fwd) > kContactMovingSpeed)) {
        kinematics.brake(dt);
        battery.step(dt, 0.0);
        return;
    }
    auto detected = update_detections();
    last_detected_ = detected;
    obstacle_memory.update(dt, kinematics.x, kinematics.y, sensor_range, detected, robot_id);
    const auto known = obstacle_memory.known(detected);  // 보이는 것 + 범위 밖 기억 (계획/복귀 판단용)

    if (motion_inhibited()) {
        battery.step(dt, 0.0);
        return;
    }
    if (straight_) {
        tick_straight(dt, detected);
        return;
    }
    if (acting_) {
        tick_action(dt);
        kinematics.brake(dt);
        battery.step(dt, 0.0);
        return;
    }
    if (order_id_.empty()) {
        set_base(idle_state());
        kinematics.brake(dt);
        battery.step(dt, 0.0);
        return;
    }
    if (current_index_ >= (int)nodes_.size()) {
        log::info("[%s] order complete: %s", robot_id.c_str(), order_id_.c_str());
        last_completed_ = std::make_pair(order_id_, order_update_id_);
        clear_order();
        kinematics.brake(dt);
        battery.step(dt, 0.0);
        return;
    }
    if (!nodes_[current_index_].released) {
        set_busy(BusySubState::WAITING);
        kinematics.brake(dt);
        battery.step(dt, 0.0);
        return;
    }
    if (segment_.empty()) {
        replan();
        if (segment_.empty()) {
            if (base_state_ != RobotState::ERROR) set_busy(BusySubState::WAITING);
            kinematics.brake(dt);
            battery.step(dt, 0.0);
            return;
        }
    }
    if (faults.stalled()) {  // 점진 장애 STALL: 이유 없이 선다 (상태는 MOVING 으로 둔다 — 정답을 보고하지 않는다)
        auto kin_state = kinematics.hold(dt);
        battery.step(dt, kin_state.velocity);
        set_busy(BusySubState::MOVING);
        return;
    }
    yield_cooldown_ = std::max(0.0, yield_cooldown_ - dt);
    if (yield_) {
        tick_yield(dt, detected);
        return;
    }
    if (try_backoff(dt, detected)) return;
    if (handle_obstacles(dt, known)) {
        note_blocked(dt, detected);
        // 장애물·다른 로봇에 막혀 오래 서 있으면 경고로 알린다. 로봇끼리 양보만으로는 좁은 통로 3대 대향 같은
        // 교착이 풀리지 않을 수 있고(교통 제어는 FMS 몫), 보고가 없으면 FMS·운영자가 알 수 없다 (QA D-26)
        stuck_for_ += dt;
        if (stuck_for_ >= kStuckWarnAfter && !stuck_warned_) {
            stuck_warned_ = true;
            char desc[96];
            std::snprintf(desc, sizeof desc, "blocked by obstacles for %.0f s at (%.2f, %.2f)", stuck_for_, physics->x(),
                          physics->y());
            set_warning("BLOCKED", desc);
            log::warning("[%s] %s", robot_id.c_str(), desc);
        }
        return;
    }
    if (stuck_warned_) std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "BLOCKED"; });
    stuck_for_ = 0.0;
    stuck_warned_ = false;
    blocked_by_.clear();
    blocked_for_ = 0.0;
    if (guard_closing(dt)) return;

    double prev_x = physics->x(), prev_y = physics->y();  // 충돌 롤백은 참 자세 기준
    auto kin_state = kinematics.step(dt);
    battery.step(dt, kin_state.velocity);

    if (check_collision(kin_state.x, kin_state.y, prev_x, prev_y)) return;

    record_trail();
    if (kinematics.is_path_complete()) on_segment_arrived();
    else set_busy(BusySubState::MOVING);
}

bool OrderExecutor::check_collision(double, double, double prev_x, double prev_y) {
    // 벽과 닿았는지는 참 자세로 본다 (오도메트리 추정이 벽 안으로 가도 충돌이 아니다). 인자 x, y 는 쓰지 않는다
    const double x = physics->x(), y = physics->y();
    if (kinematics.collided()) {  // 물리: 몸체가 벽에 눌린 채 멈춰 있다
        double force = physics->wall_force();
        log::error("[%s] collision: chassis pressed against a wall at (%.2f, %.2f) (%.0f N), order %s aborted",
                   robot_id.c_str(), x, y, force, order_id_.c_str());
        ErrorInfo e; e.error_type = "COLLISION"; e.level = ErrorLevel::FATAL;
        char desc[96];
        std::snprintf(desc, sizeof desc, "chassis pressed against a wall at (%.2f, %.2f), contact force %.0f N", x, y, force);
        e.description = desc;
        raise_fatal(e);
        return true;
    }
    if (check_obstacle_contact(true)) return true;
    if (map == nullptr || map->is_free(x, y)) return false;
    CellType cell = map->cell_at(x, y);
    log::error("[%s] collision: (%.2f, %.2f), stopping at (%.2f, %.2f), order %s aborted", robot_id.c_str(), x, y, prev_x,
               prev_y, order_id_.c_str());
    kinematics.set_pose(prev_x, prev_y);
    ErrorInfo e; e.error_type = "COLLISION"; e.level = ErrorLevel::FATAL;
    e.description = "(" + std::to_string(x) + ", " + std::to_string(y) + ") is an " +
                     std::string(cell == CellType::OCCUPIED ? "OCCUPIED" : "UNKNOWN") + " cell";
    raise_fatal(e);
    return true;
}

bool OrderExecutor::check_obstacle_contact(bool moving) {
    const double x = physics->x(), y = physics->y();
    const double r = body_disc_radius(robot_width);
    std::set<std::string> now;
    const DynamicObstacle* hit = nullptr;
    for (auto& [id, o] : obstacle_field.obstacles) {
        if (o.predicted || !o.overlaps_disc(x, y, r)) continue;   // 예측 장애물은 실제 몸체가 아니다
        now.insert(id);
        if (!hit && !colliding_ids_.count(id)) hit = &o;
    }
    colliding_ids_ = std::move(now);
    if (!hit || !moving) return false;
    const bool robot = hit->source == ObstacleSource::ROBOT;
    log::error("[%s] collision: hit %s %s at (%.2f, %.2f), order %s aborted", robot_id.c_str(),
               robot ? "robot" : "obstacle", hit->obstacle_id.c_str(), x, y, order_id_.c_str());
    ErrorInfo e; e.error_type = "COLLISION"; e.level = ErrorLevel::FATAL;
    char desc[160];
    std::snprintf(desc, sizeof desc, "hit %s %s at (%.2f, %.2f)", robot ? "robot" : "obstacle", hit->obstacle_id.c_str(), x, y);
    e.description = desc;
    raise_fatal(e);
    return true;
}

std::vector<DynamicObstacle> OrderExecutor::update_detections() {
    double x = kinematics.x, y = kinematics.y;
    std::vector<DynamicObstacle> detected;
    for (auto& [id, obs] : obstacle_field.obstacles) {
        double threshold = sensor_range;
        if (detected_obstacle_ids_.count(id)) threshold += _SENSOR_HYSTERESIS_MARGIN;
        if (obs.distance_to(x, y) <= threshold) detected.push_back(obs);
    }
    std::set<std::string> now_ids;
    for (auto& o : detected) now_ids.insert(o.obstacle_id);
    for (auto& o : detected) {
        if (!detected_obstacle_ids_.count(o.obstacle_id))
            log::info("[%s] obstacle detected: %s (%.2f, %.2f) %.2fx%.2f source=%s", robot_id.c_str(),
                      o.obstacle_id.c_str(), o.x, o.y, o.width, o.height,
                      to_string(o.source));
    }
    for (auto& id : detected_obstacle_ids_)
        if (!now_ids.count(id)) log::info("[%s] obstacle no longer detected: %s", robot_id.c_str(), id.c_str());
    detected_obstacle_ids_ = now_ids;
    return detected;
}

bool OrderExecutor::path_blocked_by(const std::vector<DynamicObstacle>& detected) const {
    if (detected.empty()) return false;
    std::vector<std::pair<double, double>> points = {{kinematics.x, kinematics.y}};
    for (auto& p : kinematics.get_state().local_path) points.push_back(p);
    if (points.size() < 2) return false;
    double margin = robot_width / 2;
    for (auto& obs : detected) {
        double hw = obs.width / 2 + margin, hh = obs.height / 2 + margin;
        double rx0 = obs.x - hw, rx1 = obs.x + hw, ry0 = obs.y - hh, ry1 = obs.y + hh;
        for (size_t i = 0; i + 1 < points.size(); ++i) {
            if (segment_intersects_rect(points[i].first, points[i].second, points[i + 1].first,
                                         points[i + 1].second, rx0, ry0, rx1, ry1))
                return true;
        }
    }
    return false;
}

bool OrderExecutor::handle_obstacles(double dt, const std::vector<DynamicObstacle>& detected) {
    since_local_plan_ += dt;
    std::vector<LpRect> rects;
    for (auto& o : detected) rects.emplace_back(o.x, o.y, o.width, o.height);
    const bool can_plan = map != nullptr && leg_nominal_.size() >= 2 && !segment_.empty();
    const LpPoint pos{kinematics.x, kinematics.y};

    if (rects.empty()) {
        if (detour_active_ && can_plan) restore_nominal();
        detour_active_ = false;
        return false;
    }
    // 현재 경로가 장애물과 겹치는가 (겹치지 않으면 지금 경로를 유지한다)
    std::vector<LpPoint> pts = {pos};
    for (auto& p : kinematics.get_state().local_path) pts.push_back(p);
    const double blocked_at = lp_blocked_distance(pts, rects, robot_width);
    if (blocked_at < 0) return false;

    // 막혔다: 달리면서 우회를 시도한다 (local_plan_rate 간격)
    if (can_plan && since_local_plan_ >= 1.0 / std::max(local_plan_rate, 0.1)) {
        since_local_plan_ = 0.0;
        leg_progress_ = lp_advance_progress(leg_nominal_, leg_progress_, pos);
        if ((centerline.enabled || path_refine.enabled) && !clearance_) clearance_ = std::make_unique<ClearanceField>(*map);
        auto t0 = std::chrono::steady_clock::now();
        auto path = local_planner.detour(*map, pos, leg_nominal_, leg_progress_, rects, robot_width, robot_length, &leg_allowed_,
                                         clearance_.get(), &centerline, smooth_enabled ? &smooth : nullptr);
        local_planner.record(robot_id, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        if (path) {
            kinematics.set_path(*path, smooth_enabled);
            kinematics.set_final_theta(nodes_[segment_.back()].position.theta);
            if (!detour_active_) log::info("[%s] detour around %zu obstacle(s)", robot_id.c_str(), rects.size());
            detour_active_ = true;
            return false;
        }
    }
    // 로컬 창 안에 우회로가 없다 (복도 전체가 막혔거나 창 밖으로 돌아가야 한다): 구간 전체를 장애물을 반영해 다시 계획한다.
    // 정상 경로(leg_nominal_)는 그대로 둔다. 길이 없으면 아래에서 선다. 재시도는 1 초 간격.
    since_global_replan_ += dt;
    if (can_plan && since_global_replan_ >= _GLOBAL_REPLAN_RETRY) {
        since_global_replan_ = 0.0;
        std::vector<std::tuple<double, double, double, double>> obs;
        for (auto& r : rects) obs.emplace_back(std::get<0>(r), std::get<1>(r), std::get<2>(r), std::get<3>(r));
        try {
            auto path = plan_segment_path(&obs);
            kinematics.set_path(path, smooth_enabled);
            kinematics.set_final_theta(nodes_[segment_.back()].position.theta);
            log::info("[%s] rerouted the whole leg around %zu obstacle(s)", robot_id.c_str(), rects.size());
            detour_active_ = true;
            return false;
        } catch (const PlanningError& e) {
            log::debug("[%s] no route around the obstacle: %s", robot_id.c_str(), e.what());
        }
    }
    // 우회로를 못 찾았다: 막힌 지점 앞에서 설 수 있는 여유가 없어졌을 때만 선다 (그전까지는 계속 접근하며 재시도)
    const double v = kinematics.get_state().velocity;
    const double stop_dist = v * v / (2 * std::max(kinematics.max_deceleration, 1e-3));
    if (blocked_at <= stop_dist + 0.3) {
        auto kin_state = kinematics.hold(dt);
        battery.step(dt, kin_state.velocity);
        set_busy(BusySubState::WAITING);
        return true;
    }
    return false;
}

OrientedBox OrderExecutor::obstacle_box(const DynamicObstacle& o) const {
    if (o.source == ObstacleSource::ROBOT) {
        auto it = peer_boxes_.find(o.obstacle_id);
        if (it != peer_boxes_.end()) return it->second;
    }
    return OrientedBox{o.x, o.y, 0.0, o.width, o.height};
}

bool OrderExecutor::backoff_pose_clear(double x, double y, double th, const std::vector<DynamicObstacle>& obstacles) const {
    if (map) {
        // 벽: 물리 충돌 원판보다 2 cm 넓은 원 둘레와 중심이 모두 FREE 여야 한다
        const double r = body_disc_radius(robot_width) + 0.02;
        if (!map->is_free(x, y)) return false;
        for (int k = 0; k < 16; ++k) {
            const double a = k * M_PI / 8;
            if (!map->is_free(x + r * std::cos(a), y + r * std::sin(a))) return false;
        }
        // 점유 존: 허가 없는 존으로 물러나지 않는다 (직선 이동과 같은 반경)
        if (!map->occupancy_zones.empty()) {
            const std::vector<std::string> empty;
            const auto& allowed = current_index_ < (int)nodes_.size() ? nodes_[current_index_].allowed_zone_ids : empty;
            if (map->traffic_blocked(x, y, std::hypot(robot_width, robot_length) / 2 + 0.1, allowed)) return false;
        }
    }
    // 뒤쪽 장애물: 물러난 자리의 안전 영역과 겹치면 안 된다. 앞쪽 것(피하려는 대상)은 멀어지므로 보지 않는다
    const OrientedBox here{physics->x(), physics->y(), physics->theta(), robot_length, robot_width};
    const OrientedBox zone{x, y, th, robot_length + 2 * safety_margin, robot_width + 2 * safety_margin};
    for (auto& o : obstacles) {
        if (o.predicted) continue;
        const OrientedBox b = obstacle_box(o);
        if (point_ahead(here, b.x, b.y)) continue;
        if (boxes_overlap(zone, b)) return false;
    }
    return true;
}

bool OrderExecutor::try_backoff(double dt, const std::vector<DynamicObstacle>& detected) {
    if (safety_margin <= 0 || backoff_distance <= 0) return false;
    backoff_cooldown_ = std::max(0.0, backoff_cooldown_ - dt);
    if (backoff_cooldown_ > 0) return false;
    // 센서는 몸체에 붙어 있으니 참 자세로 본다 (다른 로봇·장애물도 참 좌표)
    const double x = physics->x(), y = physics->y(), th = physics->theta();
    const OrientedBox zone{x, y, th, robot_length + 2 * safety_margin, robot_width + 2 * safety_margin};
    const DynamicObstacle* hit = nullptr;
    for (auto& o : detected) {
        if (o.predicted) continue;
        const OrientedBox b = obstacle_box(o);
        if (!point_ahead(zone, b.x, b.y)) continue;  // 뒤쪽 것은 후진으로 피할 수 없다
        if (boxes_overlap(zone, b)) { hit = &o; break; }
    }
    if (!hit) return false;
    if (std::abs(physics->telemetry().v_fwd) > kContactMovingSpeed) {  // 달리던 중이면 먼저 선다
        auto kin_state = kinematics.hold(dt);
        battery.step(dt, kin_state.velocity);
        set_busy(BusySubState::WAITING);
        return true;
    }
    backoff_cooldown_ = kBackoffCooldown;
    double dist = 0.0;
    for (int k = 1; k * kBackoffStep <= backoff_distance + 1e-9; ++k) {
        const double t = k * kBackoffStep;
        if (!backoff_pose_clear(x - t * std::cos(th), y - t * std::sin(th), th, detected)) break;
        dist = t;
    }
    if (dist < kBackoffStep) {
        log::debug("[%s] %s inside the safety zone but no room to back off", robot_id.c_str(), hit->obstacle_id.c_str());
        return false;
    }
    log::info("[%s] %s inside the safety zone (+%.2f m): backing off %.2f m", robot_id.c_str(), hit->obstacle_id.c_str(),
              safety_margin, dist);
    // 제어는 추정 자세로 돈다: 목표도 추정 자세 기준 뒤쪽
    straight_ = StraightMotion{kinematics.x - dist * std::cos(kinematics.theta), kinematics.y - dist * std::sin(kinematics.theta),
                               backoff_speed, StraightPurpose::BACKOFF};
    kinematics.set_path({});
    detour_active_ = false;
    set_busy(BusySubState::MOVING);
    return true;
}

bool OrderExecutor::guard_closing(double dt) {
    if (closing_horizon <= 0 || peer_boxes_.empty()) return false;
    const auto ks = kinematics.get_state();
    // 내 경로 (추정 자세 기준). 정지 중이어도 출발하면 닿을지 보려고 최소 속도를 둔다
    std::vector<LpPoint> pts = {{kinematics.x, kinematics.y}};
    for (auto& p : ks.local_path) pts.push_back(p);
    if (pts.size() < 2) return false;
    const double v_me = std::max(std::abs(ks.velocity), kClosingMinSpeed);
    const double m = safety_margin + kClosingBuffer;
    // 경로 위 거리 s 의 자리와 방향
    auto at = [&](double s, double& x, double& y, double& th) {
        for (size_t i = 1; i < pts.size(); ++i) {
            const double dx = pts[i].first - pts[i - 1].first, dy = pts[i].second - pts[i - 1].second;
            const double L = std::hypot(dx, dy);
            if (L < 1e-6) continue;
            th = std::atan2(dy, dx);
            if (s <= L || i + 1 == pts.size()) {
                const double u = std::min(s, L) / L;
                x = pts[i - 1].first + u * dx; y = pts[i - 1].second + u * dy;
                return;
            }
            s -= L;
        }
        x = pts.back().first; y = pts.back().second;
    };
    std::string hit;
    double hit_t = 0.0;
    for (auto& [id, b] : peer_boxes_) {
        const double vp = peer_speed_.count(id) ? peer_speed_.at(id) : 0.0;
        if (std::abs(vp) <= kYieldPeerMoving) continue;   // 서 있는 로봇은 장애물 처리·후진이 맡는다
        if (std::hypot(b.x - kinematics.x, b.y - kinematics.y) > closing_horizon * (v_me + std::abs(vp)) + 2.0) continue;
        const OrientedBox now_me{kinematics.x, kinematics.y, kinematics.theta, robot_length + 2 * m, robot_width + 2 * m};
        if (boxes_overlap(now_me, OrientedBox{b.x, b.y, b.theta, b.length + 2 * m, b.width + 2 * m})) continue;  // 이미 붙음: 후진이 맡는다
        for (double t = kClosingStep; t <= closing_horizon + 1e-9; t += kClosingStep) {
            double x = 0, y = 0, th = kinematics.theta;
            at(v_me * t, x, y, th);
            const OrientedBox me{x, y, th, robot_length + 2 * m, robot_width + 2 * m};
            const OrientedBox pb{b.x + vp * t * std::cos(b.theta), b.y + vp * t * std::sin(b.theta), b.theta, b.length, b.width};
            if (!boxes_overlap(me, pb)) continue;
            if (!point_ahead(me, pb.x, pb.y)) break;     // 뒤에서 오는 로봇: 서도 소용없다
            hit = id; hit_t = t;
            break;
        }
        if (hit.empty()) continue;
        // 둘 다 달린다: 곧 닿지 않으면 ID 가 큰 쪽만 선다
        if (hit_t > kClosingImminent && robot_id < hit.substr(6)) { hit.clear(); continue; }
        break;
    }
    closing_log_cooldown_ = std::max(0.0, closing_log_cooldown_ - dt);
    if (hit.empty()) return false;
    // 섰다 풀렸다를 되풀이하므로 같은 상대는 5 초에 한 번만 남긴다
    if (closing_with_ != hit || closing_log_cooldown_ <= 0) {
        log::info("[%s] closing on %s in %.1f s: holding", robot_id.c_str(), hit.c_str(), hit_t);
        closing_log_cooldown_ = 5.0;
    }
    closing_with_ = hit;
    auto kin_state = kinematics.hold(dt);
    battery.step(dt, kin_state.velocity);
    set_busy(BusySubState::WAITING);
    return true;
}

void OrderExecutor::record_trail() {
    const std::pair<double, double> p{kinematics.x, kinematics.y};
    if (!trail_.empty() && std::hypot(p.first - trail_.back().first, p.second - trail_.back().second) < kTrailSpacing) return;
    trail_.push_back(p);
    while (trail_.size() > kTrailMax) trail_.pop_front();
}

void OrderExecutor::note_blocked(double dt, const std::vector<DynamicObstacle>& detected) {
    // 서서 기다리는 중: 앞을 막은 것이 다른 로봇이고, 나도 그 로봇 앞을 막고 있으면(서로 마주 봄) 교착 후보다
    if (yield_after <= 0) return;
    const OrientedBox me{physics->x(), physics->y(), physics->theta(), robot_length, robot_width};
    std::string best;
    double best_d = kYieldPeerRange;
    for (auto& o : detected) {
        if (o.predicted || o.source != ObstacleSource::ROBOT) continue;
        auto it = peer_boxes_.find(o.obstacle_id);
        if (it == peer_boxes_.end()) continue;
        const OrientedBox& b = it->second;
        const double d = std::hypot(b.x - me.x, b.y - me.y);
        if (d < best_d && point_ahead(me, b.x, b.y) && point_ahead(b, me.x, me.y)) { best = o.obstacle_id; best_d = d; }
    }
    if (best.empty()) { blocked_by_.clear(); blocked_for_ = 0.0; return; }
    if (best != blocked_by_) { blocked_by_ = best; blocked_for_ = 0.0; }
    blocked_for_ += dt;
    if (blocked_for_ < yield_after || yield_cooldown_ > 0) return;
    const double v = peer_speed_.count(best) ? peer_speed_[best] : 0.0;
    if (std::abs(v) > kYieldPeerStill) return;                        // 상대가 움직이고 있으면 기다린다
    if (!(("robot:" + robot_id) > best)) return;                       // ID 가 작은 쪽은 제자리에서 기다린다
    const OrientedBox& pb = peer_boxes_[best];
    yield_ = Yield{best, pb.x, pb.y, 0.0};
    if (!start_yield_retreat(detected)) {
        yield_.reset();
        yield_cooldown_ = kYieldCooldown;
        return;
    }
    log::info("[%s] head-on with %s for %.0f s: yielding (retreating along my own trail)", robot_id.c_str(),
              best.c_str(), blocked_for_);
}

bool OrderExecutor::start_yield_retreat(const std::vector<DynamicObstacle>& detected) {
    // 지나온 길(trail_)을 거꾸로 따라 yield_step 만큼 물러난다. 다른 장애물(상대 제외)에 가까운 점에서 멈춘다.
    if (yield_->retreated >= yield_max - 1e-6) return false;
    std::vector<std::pair<double, double>> path;
    double len = 0.0;
    double px = kinematics.x, py = kinematics.y;
    size_t used = 0;
    const double step = std::min(yield_step, yield_max - yield_->retreated);
    for (auto it = trail_.rbegin(); it != trail_.rend() && len < step; ++it) {
        bool near_other = false;
        for (auto& o : detected) {
            if (o.predicted || o.obstacle_id == yield_->peer) continue;
            const OrientedBox b = obstacle_box(o);
            if (boxes_overlap(OrientedBox{it->first, it->second, 0.0, robot_length + 0.3, robot_length + 0.3}, b)) {
                near_other = true;
                break;
            }
        }
        if (near_other) break;
        const double d = std::hypot(it->first - px, it->second - py);
        if (d > 1e-3) {
            path.push_back(*it);
            len += d;
            px = it->first; py = it->second;
        }
        ++used;
    }
    if (len < kYieldMinRetreat) return false;
    for (size_t i = 0; i < used && !trail_.empty(); ++i) trail_.pop_back();
    kinematics.set_path(path, false);
    yield_->retreated += len;
    yield_->retreating = true;
    yield_->hold = 0.0;
    set_busy(BusySubState::MOVING);
    log::info("[%s] yield: retreating %.1f m (total %.1f m) for %s", robot_id.c_str(), len, yield_->retreated,
              yield_->peer.c_str());
    return true;
}

void OrderExecutor::tick_yield(double dt, const std::vector<DynamicObstacle>& detected) {
    Yield& y = *yield_;
    // 상대가 움직였나: 속도가 나거나 양보를 시작한 자리에서 벗어났거나, 이제 보이지 않는다
    auto it = peer_boxes_.find(y.peer);
    const bool gone = it == peer_boxes_.end();
    const bool moved = gone || std::abs(peer_speed_[y.peer]) > kYieldPeerMoving ||
                       std::hypot(it->second.x - y.px, it->second.y - y.py) > kYieldPeerMoved;
    if (moved) y.moved_for += dt;
    if (y.retreating) {
        std::vector<DynamicObstacle> others;
        for (auto& o : detected) if (o.obstacle_id != y.peer) others.push_back(o);
        if (path_blocked_by(others)) {  // 물러나는 길에 다른 것이 들어왔다: 그 자리에서 기다린다
            auto kin_state = kinematics.hold(dt);
            battery.step(dt, kin_state.velocity);
            set_busy(BusySubState::WAITING);
            y.retreating = !kinematics.get_state().local_path.empty();
            if (!y.retreating) y.hold = 0.0;
            return;
        }
        double prev_x = physics->x(), prev_y = physics->y();
        auto kin_state = kinematics.step(dt);
        battery.step(dt, kin_state.velocity);
        if (check_collision(kin_state.x, kin_state.y, prev_x, prev_y)) return;
        set_busy(BusySubState::MOVING);
        if (kinematics.is_path_complete()) { y.retreating = false; y.hold = 0.0; }
        return;
    }
    kinematics.brake(dt);
    battery.step(dt, 0.0);
    set_busy(BusySubState::WAITING);
    y.hold += dt;
    if (y.moved_for >= kYieldAfterPeerMoved) { finish_yield("peer moved"); return; }
    if (moved) return;                       // 움직이기 시작했다: 잠깐 더 비켜 준다
    if (y.hold < kYieldHold) return;
    if (start_yield_retreat(detected)) return;  // 그래도 상대가 못 나온다: 더 물러난다
    finish_yield("no more room behind");
}

void OrderExecutor::finish_yield(const char* why) {
    log::info("[%s] yield to %s done (%s) -- replanning", robot_id.c_str(), yield_->peer.c_str(), why);
    yield_.reset();
    blocked_by_.clear();
    blocked_for_ = 0.0;
    yield_cooldown_ = kYieldCooldown;
    replan();
}

void OrderExecutor::restore_nominal() {
    // 장애물이 사라졌다. 이미 정상 경로 위에 있으면 그대로 두고, 벗어나 있으면 정상 경로의 조금 앞 지점으로 복귀한다.
    const LpPoint pos{kinematics.x, kinematics.y};
    leg_progress_ = lp_advance_progress(leg_nominal_, leg_progress_, pos);
    const auto& a = leg_nominal_[leg_progress_];
    const auto& b = leg_nominal_[leg_progress_ + 1];
    double vx = b.first - a.first, vy = b.second - a.second, len2 = vx * vx + vy * vy;
    double u = len2 > 0 ? std::clamp(((pos.first - a.first) * vx + (pos.second - a.second) * vy) / len2, 0.0, 1.0) : 0.0;
    if (std::hypot(a.first + u * vx - pos.first, a.second + u * vy - pos.second) < 0.15) return;  // 이미 정상 경로 위
    auto path = local_planner.rejoin(*map, pos, leg_nominal_, leg_progress_, robot_width, robot_length, leg_allowed_,
                                     smooth_enabled ? &smooth : nullptr);
    if (path) {
        kinematics.set_path(*path, smooth_enabled);
        kinematics.set_final_theta(nodes_[segment_.back()].position.theta);
        log::info("[%s] rejoining the planned path", robot_id.c_str());
    } else {
        log::info("[%s] no direct way back to the planned path -- replanning the leg", robot_id.c_str());
        replan();
    }
}

void OrderExecutor::raise_fatal(ErrorInfo error) {
    errors_.push_back(std::move(error));
    kinematics.emergency_stop();
    clear_order();
    set_base(RobotState::ERROR);
}

void OrderExecutor::tick_faults(double dt) {
    const bool moving = base_state_ == RobotState::BUSY && sub_state_ == BusySubState::MOVING;
    for (auto& name : faults.tick(dt, moving, fault_rng))
        log::info("[%s] FAULT_CLEARED %s (duration over, t=%.2f)", robot_id.c_str(), name.c_str(), sim_time_);
    battery.fault_factor = faults.drain_factor();
    const double sigma = faults.pose_sigma();
    if (sigma > 0) {
        std::normal_distribution<double> n(0.0, sigma);
        pose_noise_x_ = n(fault_rng);
        pose_noise_y_ = n(fault_rng);
    } else {
        pose_noise_x_ = pose_noise_y_ = 0.0;
    }
}

void OrderExecutor::set_warning(const char* type, const std::string& desc) {
    std::erase_if(errors_, [&](const ErrorInfo& e) { return e.error_type == type; });
    errors_.push_back(ErrorInfo{type, ErrorLevel::WARNING, desc});
}

void OrderExecutor::reject_order(const Order& order, const std::string& why) {
    log::warning("[%s] ORDER_REJECTED %s update=%d: %s", robot_id.c_str(), order.order_id.c_str(), order.order_update_id,
                 why.c_str());
    set_warning("ORDER_REJECTED", "order " + order.order_id + " update " + std::to_string(order.order_update_id) + ": " + why);
}

void OrderExecutor::report_map_sync_failed(const std::string& map_uid, const std::string& map_version, const std::string& why) {
    log::warning("[%s] MAP_SYNC_FAILED map_id=%s version=%s: %s", robot_id.c_str(), map_uid.c_str(), map_version.c_str(),
                 why.c_str());
    set_warning("MAP_SYNC_FAILED", "map " + map_uid + " version " + map_version + ": " + why);
}

bool OrderExecutor::has_error(const char* type) const {
    return std::any_of(errors_.begin(), errors_.end(), [&](const ErrorInfo& e) { return e.error_type == type; });
}

void OrderExecutor::fail_action(const char* error_type, const std::string& desc) {
    if (acting_) set_action_status(acting_->action_id, ActionStatus::FAILED);
    log::error("[%s] %s: %s -- order %s aborted", robot_id.c_str(), error_type, desc.c_str(), order_id_.c_str());
    raise_fatal(ErrorInfo{error_type, ErrorLevel::FATAL, desc});
}

void OrderExecutor::check_battery() {
    const double c = battery.charge;
    const double prev = prev_charge_ < 0 ? c : prev_charge_;
    prev_charge_ = c;
    // 낮음: 알림만 (FMS 가 충전 보낼 근거). 2% 히스테리시스로 깜빡임 방지
    if (c < battery_low && !has_error("LOW_BATTERY")) {
        errors_.push_back(ErrorInfo{"LOW_BATTERY", ErrorLevel::WARNING, "battery below " + std::to_string((int)battery_low) + "%"});
        log::warning("[%s] LOW_BATTERY: %.1f%%", robot_id.c_str(), c);
    } else if (c >= battery_low + 2.0 && has_error("LOW_BATTERY")) {
        std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "LOW_BATTERY"; });
    }
    if (battery.charging) return;
    if (c <= 0.0) {
        if (!has_error("BATTERY_DEPLETED")) {
            log::error("[%s] BATTERY_DEPLETED: cannot drive (order %s aborted)", robot_id.c_str(), order_id_.c_str());
            raise_fatal(ErrorInfo{"BATTERY_DEPLETED", ErrorLevel::FATAL, "battery depleted (0%): cannot drive"});
        }
        return;
    }
    // 위험: 내려가며 통과하는 순간 한 번만 (RESET_ERROR 뒤에는 DOCK 오더로 충전하러 갈 수 있게)
    if (prev >= battery_critical && c < battery_critical) {
        char desc[96];
        std::snprintf(desc, sizeof desc, "battery %.1f%% < %.1f%%: send to a charger (DOCK)", c, battery_critical);
        log::error("[%s] BATTERY_CRITICAL: %s (order %s aborted)", robot_id.c_str(), desc, order_id_.c_str());
        raise_fatal(ErrorInfo{"BATTERY_CRITICAL", ErrorLevel::FATAL, desc});
    }
}

void OrderExecutor::tick_action(double dt) {
    if (acting_->action_type == ActionType::CHARGE) set_base(RobotState::CHARGING);
    else set_busy(BusySubState::ACTING);

    acting_elapsed_ += dt;
    if (acting_elapsed_ < acting_->duration) return;
    set_action_status(acting_->action_id, ActionStatus::FINISHED);
    update_loads(*acting_);
    log::info("[%s] action complete: %s (%s)", robot_id.c_str(), acting_->action_id.c_str(),
              to_string(acting_->action_type).c_str());
    acting_ = std::nullopt;
    acting_elapsed_ = 0.0;
    battery.charging = docked_charging();
    replan();
}

void OrderExecutor::tick_straight(double dt, const std::vector<DynamicObstacle>& detected) {
    const StraightMotion m = *straight_;
    if (m.purpose == StraightPurpose::BACKOFF) {
        // 후진 경로는 시작할 때 벽·점유 존·뒤쪽 장애물을 확인했다. 그사이 뒤로 무언가 들어오면 그 자리에서 멈춘다.
        const double th = physics->theta();
        if (!backoff_pose_clear(physics->x() - 0.05 * std::cos(th), physics->y() - 0.05 * std::sin(th), th, detected)) {
            log::info("[%s] backoff stopped early: something behind at (%.2f, %.2f)", robot_id.c_str(), kinematics.x, kinematics.y);
            kinematics.emergency_stop();
            finish_straight();
            return;
        }
        if (!kinematics.straight_active()) kinematics.set_straight(m.tx, m.ty, m.speed);
        set_busy(BusySubState::MOVING);
        double prev_x = physics->x(), prev_y = physics->y();
        auto kin_state = kinematics.step(dt);
        battery.step(dt, kin_state.velocity);
        if (check_collision(kin_state.x, kin_state.y, prev_x, prev_y)) return;
        if (!kinematics.straight_active()) finish_straight();
        return;
    }
    if (map && !map->occupancy_zones.empty()) {
        const std::vector<std::string> empty;
        const auto& allowed = current_index_ < (int)nodes_.size() ? nodes_[current_index_].allowed_zone_ids : empty;
        const double d = std::hypot(m.tx-kinematics.x, m.ty-kinematics.y);
        const int count = std::max(1, (int)std::ceil(d / 0.02));
        for (int i = 0; i <= count; ++i) {
            const double t = (double)i / count;
            if (map->traffic_blocked(kinematics.x+t*(m.tx-kinematics.x), kinematics.y+t*(m.ty-kinematics.y),
                                     std::hypot(robot_width, robot_length)/2+0.1, allowed)) {
                raise_fatal(ErrorInfo{"TRAFFIC_BLOCKED", ErrorLevel::FATAL, "직선 이동이 미허가 점유 존을 통과합니다"});
                kinematics.brake(dt);
                return;
            }
        }
    }
    if (!kinematics.straight_active()) kinematics.set_straight(m.tx, m.ty, m.speed);  // 시작, 또는 PAUSE 등에서 재개
    if (path_blocked_by(detected)) {  // 직선 구간은 우회하지 않는다. 비켜날 때까지 기다린다
        auto kin_state = kinematics.hold(dt);
        battery.step(dt, kin_state.velocity);
        set_busy(BusySubState::WAITING);
        return;
    }
    set_busy(m.purpose == StraightPurpose::UNDOCK ? BusySubState::MOVING : BusySubState::ACTING);
    double prev_x = physics->x(), prev_y = physics->y();  // 충돌 롤백은 참 자세 기준
    auto kin_state = kinematics.step(dt);
    battery.step(dt, kin_state.velocity);
    // 도킹 진입 끝: 충전기 뒤 벽에 앞이 닿았고 목표 근처면 접점에 닿은 것으로 보고 멈춘다 (실제 로봇도 접촉으로 도킹을
    // 끝낸다). 충전기 자리가 벽에 바짝 붙은 맵(cleanroom2 충전소 A~F, 앞면과 벽 사이 1 cm)에서 위치 추정 오차 몇 cm
    // 때문에 몸체가 벽을 미는 것을 충돌로 치던 것을 막는다. 멀리서 닿으면 그대로 충돌이다.
    if (m.purpose == StraightPurpose::DOCK_IN && kinematics.collided() &&
        std::hypot(physics->x() - m.tx, physics->y() - m.ty) <= kDockContactReach) {
        log::info("[%s] dock: front touched the wall %.3f m before the target, treating as contact", robot_id.c_str(),
                  std::hypot(physics->x() - m.tx, physics->y() - m.ty));
        kinematics.emergency_stop();
        finish_straight();
        return;
    }
    if (check_collision(kin_state.x, kin_state.y, prev_x, prev_y)) return;
    if (!kinematics.straight_active()) finish_straight();
}

void OrderExecutor::finish_straight() {
    const StraightMotion m = *straight_;
    straight_.reset();
    switch (m.purpose) {
        case StraightPurpose::ACTION:
        case StraightPurpose::DOCK_IN:
            if (m.purpose == StraightPurpose::DOCK_IN && docked_->charger && docked_->station) {
                // 접점은 실제 몸이 닿아야 한다: 참 자세로 본다 (추정 오차 + 도킹 오차가 허용 오차 안이어야)
                const Charger& c = *docked_->station;
                double off = std::hypot(physics->x() - c.x, physics->y() - c.y);
                double dth = std::abs(std::atan2(std::sin(physics->theta() - c.theta), std::cos(physics->theta() - c.theta)));
                bool side_ok = c.entry.empty() || c.entry == docked_->entry;
                if (off > c.tol_xy || dth > c.tol_theta || !side_ok) {
                    char desc[200];
                    if (!side_ok)
                        std::snprintf(desc, sizeof desc, "charger %s needs %s entry, robot entered %s", c.id.c_str(),
                                      c.entry.c_str(), docked_->entry.c_str());
                    else
                        std::snprintf(desc, sizeof desc, "no contact with charger %s: off %.3f m / %.3f rad (tol %.3f m / %.3f rad)",
                                      c.id.c_str(), off, dth, c.tol_xy, c.tol_theta);
                    fail_action("DOCK_FAILED", desc);  // docked_ 는 남는다: 다음 이동 때 먼저 빠져나온다
                    return;
                }
            }
            if (m.purpose == StraightPurpose::DOCK_IN) {
                docked_->contact = true;
                battery.charging = docked_->charger;
                if (docked_->charger && docked_->station)
                    log::info("[%s] docked on charger %s at (%.2f, %.2f): charging, jobs accepted from %.1f%% (now %.1f%%)",
                              robot_id.c_str(), docked_->station->id.c_str(), kinematics.x, kinematics.y,
                              docked_->min_charge, battery.charge);
                else if (docked_->charger)
                    log::info("[%s] docked at (%.2f, %.2f): charging, jobs accepted from %.1f%% (now %.1f%%)",
                              robot_id.c_str(), kinematics.x, kinematics.y, docked_->min_charge, battery.charge);
                else
                    log::info("[%s] parked at (%.2f, %.2f)", robot_id.c_str(), kinematics.x, kinematics.y);
            }
            if (acting_) {
                set_action_status(acting_->action_id, ActionStatus::FINISHED);
                log::info("[%s] action complete: %s (%s)", robot_id.c_str(), acting_->action_id.c_str(),
                          to_string(acting_->action_type).c_str());
            }
            acting_ = std::nullopt;
            acting_elapsed_ = 0.0;
            break;
        case StraightPurpose::UNDOCK:
            log::info("[%s] undocked to (%.2f, %.2f)", robot_id.c_str(), kinematics.x, kinematics.y);
            docked_.reset();
            break;
        case StraightPurpose::BACKOFF:
            log::info("[%s] backoff done at (%.2f, %.2f) -- replanning", robot_id.c_str(), kinematics.x, kinematics.y);
            backoff_cooldown_ = kBackoffCooldown;
            break;
    }
    replan();
}

void OrderExecutor::start_undock() {
    Docked& d = *docked_;
    d.contact = false;
    battery.charging = false;
    straight_ = StraightMotion{d.exit_x, d.exit_y, d.speed, StraightPurpose::UNDOCK};
    kinematics.set_path({});
    set_busy(BusySubState::MOVING);
    log::info("[%s] undocking: straight to (%.2f, %.2f) before planning", robot_id.c_str(), d.exit_x, d.exit_y);
}

std::pair<double, double> OrderExecutor::approach_point(const OrderNode& node) const {
    // DOCK/PARK 노드 position 은 진입 완료 자세. FORWARD 진입이면 그 뒤쪽(heading 반대),
    // BACKWARD 진입이면 그 앞쪽에서 출발해야 heading 을 유지한 채 직선으로 들어간다.
    const Action& a = *node.action;
    double d = param_double(a.params, "undock_distance", 0.0);
    double sign = param_string(a.params, "entry", "FORWARD") == "FORWARD" ? -1.0 : 1.0;
    double th = node.position.theta;
    return {node.position.x + sign * d * std::cos(th), node.position.y + sign * d * std::sin(th)};
}

void OrderExecutor::replan() {
    if (straight_) return;  // 직선 이동 중 (끝나면 finish_straight 가 다시 부른다)
    yield_.reset();         // 재개·오더 갱신 등으로 다시 계획하면 양보는 끝낸다
    segment_.clear();
    if (motion_inhibited() || order_id_.empty()) {
        kinematics.set_path({});
        return;
    }
    // 현재 목적지(다음 노드 하나)까지만 계획한다. 그 뒤 노드는 도착한 다음에 (그때의 위치/장애물로) 계획한다.
    if (current_index_ < (int)nodes_.size() && nodes_[current_index_].released) segment_.push_back(current_index_);
    if (segment_.empty()) {
        log::debug("[%s] skipping replan: no released nodes in this segment", robot_id.c_str());
        kinematics.set_path({});
        return;
    }
    if (docked_) {  // 도크/주차 칸 안은 A* 로 못 나온다. 진입했던 직선을 되짚어 먼저 빠져나온다
        segment_.clear();
        start_undock();
        return;
    }
    log::info("[%s] planning path from (%.2f, %.2f)", robot_id.c_str(), kinematics.x, kinematics.y);
    try {
        auto path = plan_segment_path();
        log::info("[%s] path planned: %zu waypoints", robot_id.c_str(), path.size());
        leg_nominal_ = path;
        leg_progress_ = 0;
        detour_active_ = false;
        ++nav_version_;
        since_local_plan_ = 1.0;
        kinematics.set_path(path, smooth_enabled && map != nullptr);
        kinematics.set_final_theta(nodes_[segment_.back()].position.theta);
    } catch (const PlanningError& e) {
        log::error("[%s] path planning failed: %s", robot_id.c_str(), e.what());
        segment_.clear();
        char at[64];
        std::snprintf(at, sizeof at, " [robot at (%.2f, %.2f)]", kinematics.x, kinematics.y);
        ErrorInfo err; err.error_type = "NO_PATH"; err.level = ErrorLevel::FATAL; err.description = std::string(e.what()) + at;
        raise_fatal(err);
    }
}

std::vector<std::pair<double, double>> OrderExecutor::plan_segment_path(
    const std::vector<std::tuple<double, double, double, double>>* dynamic_obstacles) {
    std::vector<std::pair<double, double>> targets;
    for (int i : segment_) {
        auto& n = nodes_[i];
        bool docking = n.action && (n.action->action_type == ActionType::DOCK || n.action->action_type == ActionType::PARK);
        targets.push_back(docking ? approach_point(n) : std::make_pair(n.position.x, n.position.y));
    }

    if (map == nullptr) return targets;

    std::vector<std::pair<double, double>> full_path;
    std::pair<double, double> start = {kinematics.x, kinematics.y};
    for (size_t k = 0; k < targets.size(); ++k) {
        const auto& target = targets[k];
        if (!dynamic_obstacles) {  // 새 구간: 열어 줄 구역을 정한다
            const auto& node = nodes_[segment_[k]];
            leg_allowed_ = node.allowed_zone_ids;
            for (auto& id : map->open_work_zones(start, {target, {node.position.x, node.position.y}}, robot_width))
                leg_allowed_.push_back(id);
        }
        const auto& allowed = leg_allowed_;
        if ((centerline.enabled || path_refine.enabled) && !clearance_) clearance_ = std::make_unique<ClearanceField>(*map);
        // 로컬 우회의 곡선화가 쓰는 넓은 팽창 grid 를 미리 만들어 둔다 (캐시됨. 큰 맵에서 첫 우회 tick 이 1 초 넘게 멈추지 않게)
        if (smooth_enabled) static_wall_grid(*map, robot_width, robot_length, smooth.extra_clearance);
        // 복도 중앙 주행은 동적 장애물 회피 경로에도 쓴다 (장애물은 grid 에서 막히고, 거리 장은 벽 기준 선호만 준다).
        auto seg = plan_path(*map, start, target, robot_width, robot_length, dynamic_obstacles, &allowed,
                             clearance_.get(), &centerline);
        // 동적 장애물 회피 경로는 다듬지 않는다 (거리 장이 정적 맵 기준이라 장애물을 모름).
        if (path_refine.enabled && !dynamic_obstacles && seg.size() >= 2 && map->occupancy_zones.empty() && map->work_zones.empty()) {
            seg = refine_path(*map, *clearance_, start, seg, robot_width, path_refine);
        }
        // 곡선 주행: 중간 코너를 Bézier 로 다듬는다 (PSO 이후). 실패한 코너는 원래대로 둔다.
        if (smooth_enabled) seg = smooth_path(*map, seg, robot_width, robot_length, dynamic_obstacles, &allowed, smooth);
        full_path.insert(full_path.end(), seg.begin(), seg.end());
        start = target;
    }
    return full_path;
}

void OrderExecutor::on_segment_arrived() {
    if (segment_.empty()) { replan(); return; }
    int node_index = segment_.back();
    auto node = nodes_[node_index];
    segment_.clear();

    last_node_id_ = node.node_id;
    last_node_sequence_id_ = node.sequence_id;
    current_index_ = std::max(current_index_, node_index + 1);

    if (node.action && get_action_status(node.action->action_id, ActionStatus::WAITING) != ActionStatus::FINISHED) {
        acting_ = node.action;
        acting_elapsed_ = 0.0;
        set_action_status(node.action->action_id, ActionStatus::RUNNING);
        const Action& a = *node.action;
        double speed = param_double(a.params, "speed", _STRAIGHT_SPEED);
        if (a.action_type == ActionType::STRAIGHT) {
            // 노드 theta 방향으로 distance 만큼 (음수면 후진). 실제 heading 은 정렬 허용오차(~1도)만큼
            // 어긋나 있을 수 있지만 도착 오차는 시뮬레이션하지 않으므로 지령 방향 기준 목표점으로 간다.
            double d = param_double(a.params, "distance", 0.0);
            double th = node.position.theta;
            straight_ = StraightMotion{node.position.x + d * std::cos(th), node.position.y + d * std::sin(th), speed,
                                       StraightPurpose::ACTION};
            set_busy(BusySubState::ACTING);
            log::info("[%s] action started: %s (STRAIGHT %+.2fm)", robot_id.c_str(), a.action_id.c_str(), d);
            return;
        }
        if (a.action_type == ActionType::DOCK || a.action_type == ActionType::PARK) {
            bool charger = a.action_type == ActionType::DOCK;
            std::optional<Charger> station;
            if (charger) {
                // 충전기는 맵에 있는 물리 설비다 (chargers.json). 노드 근처에 없으면 들어가지 않는다
                const Charger* c = find_charger(chargers_, node.position.x, node.position.y, node.position.theta);
                // chargers.json 이 없는 맵은 검사하지 않는다 (충전기 없이 DOCK 을 허용하던 이전 동작)
                if (c == nullptr && !chargers_.empty()) {
                    char desc[160];
                    std::snprintf(desc, sizeof desc, "no charger at (%.2f, %.2f, %.2f) (map has %zu)",
                                  node.position.x, node.position.y, node.position.theta, chargers_.size());
                    fail_action("DOCK_FAILED", desc);
                    return;
                }
                if (c) station = *c;
            }
            // 진입 직전 자세(= 지금 위치)가 언도킹 목표. 진입을 시작하는 순간부터 도킹 상태로 친다
            docked_ = Docked{charger, station, param_string(a.params, "entry", "FORWARD"), kinematics.x, kinematics.y,
                             charger ? param_double(a.params, "min_charge", 0.0) : 0.0, speed};
            straight_ = StraightMotion{node.position.x, node.position.y, speed, StraightPurpose::DOCK_IN};
            set_busy(BusySubState::ACTING);
            log::info("[%s] action started: %s (%s %s, %.2fm straight in)", robot_id.c_str(), a.action_id.c_str(),
                      to_string(a.action_type).c_str(), param_string(a.params, "entry", "").c_str(),
                      std::hypot(node.position.x - kinematics.x, node.position.y - kinematics.y));
            return;
        }
        if (node.action->action_type == ActionType::CHARGE) {
            // 제자리 충전은 충전기 접점에 붙어 있을 때만 된다 (DOCK 으로 들어간 뒤)
            if (!docked_charging()) {
                fail_action("CHARGE_FAILED", "not docked on a charger (DOCK first)");
                return;
            }
            set_base(RobotState::CHARGING);
            battery.charging = true;
        } else {
            set_busy(BusySubState::ACTING);
        }
        log::info("[%s] action started: %s (%s, %.1fs)", robot_id.c_str(), node.action->action_id.c_str(),
                  to_string(node.action->action_type).c_str(), node.action->duration);
        return;
    }

    replan();
    if (segment_.empty() && base_state_ != RobotState::ERROR) {
        if (current_index_ < (int)nodes_.size()) set_busy(BusySubState::WAITING);
        else set_base(RobotState::IDLE);
    }
}

void OrderExecutor::clear_order() {
    yield_.reset();
    blocked_by_.clear();
    blocked_for_ = 0.0;
    stuck_for_ = 0.0;
    if (stuck_warned_) std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "BLOCKED"; });
    stuck_warned_ = false;
    order_id_.clear();
    order_update_id_ = 0;
    nodes_.clear();
    current_index_ = 0;
    segment_.clear();
    acting_ = std::nullopt;
    acting_elapsed_ = 0.0;
    action_states_.clear();
    straight_.reset();  // docked_ 는 남긴다 (다음 이동 때 먼저 언도킹)
    kinematics.set_path({});
    battery.charging = docked_charging();
    leg_nominal_.clear();
    detour_active_ = false;
    nav_changed();
    set_base(idle_state());
}

void OrderExecutor::set_unlocalized(const char* why) {
    localization_ = LocalizationState::UNLOCALIZED;
    loc_score_ = 0.0;
    loc_hint_.reset();
    physics->set_tracking(false);
    kinematics.emergency_stop();
    log::warning("[%s] UNLOCALIZED (%s): send a pose hint (INIT_POSITION) before driving", robot_id.c_str(), why);
}

bool OrderExecutor::localize_hint(double x, double y, double theta) {
    if (map == nullptr) {
        log::warning("[%s] pose hint ignored: no map to match against (wait for SET_MAP or force localize)",
                     robot_id.c_str());
        return false;
    }
    if (!map->in_bounds(x, y)) {
        log::warning("[%s] pose hint ignored: (%.2f, %.2f) is outside the map", robot_id.c_str(), x, y);
        return false;
    }
    theta = std::atan2(std::sin(theta), std::cos(theta));
    kinematics.emergency_stop();
    physics->set_tracking(false);
    physics->set_estimate(x, y, theta);  // 로봇이 아는 자세 = 힌트 (매칭이 끝나면 고친다)
    kinematics.resync();
    localization_ = LocalizationState::LOCALIZING;
    loc_hint_ = Pose2{x, y, theta};
    loc_timer_ = localize_time;
    log::info("[%s] localizing around hint (%.2f, %.2f, %.2f)", robot_id.c_str(), x, y, theta);
    return true;
}

void OrderExecutor::tick_localization(double dt) {
    if (localization_ != LocalizationState::LOCALIZING) return;
    loc_timer_ -= dt;
    if (loc_timer_ > 0.0) return;
    if (map == nullptr || !loc_hint_) {
        set_unlocalized("map lost while localizing");
        return;
    }
    if (!matcher_) matcher_ = std::make_unique<ScanMatcher>(*map, 0.05, match_params.sigma_hit);
    // 가상 라이다는 참 자세에서 잰다. 매칭은 그 스캔만 보고 힌트 주변을 찾는다 (참 자세를 모른다)
    Pose2 truth{physics->x(), physics->y(), physics->theta()};
    auto scan = matcher_->simulate_scan(truth, lidar, lidar_rng);
    MatchResult r = matcher_->match(scan, *loc_hint_, match_params);
    loc_score_ = r.score;
    std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "LOCALIZATION_FAILED"; });
    if (r.ok) {
        physics->set_estimate(r.pose.x, r.pose.y, r.pose.theta);
        physics->set_tracking(true);
        kinematics.resync();
        localization_ = LocalizationState::LOCALIZED;
        loc_hint_.reset();
        // 위치를 몰라 거절했던 오더의 경고는 이제 이유가 없다 (남아 있으면 운영자가 아직 문제가 있다고 본다)
        std::erase_if(errors_, [](const ErrorInfo& e) {
            return e.error_type == "ORDER_REJECTED" && e.description.find("localization=UNLOCALIZED") != std::string::npos;
        });
        log::info("[%s] LOCALIZED at (%.3f, %.3f, %.3f), score %.3f (%d scan points)", robot_id.c_str(), r.pose.x,
                  r.pose.y, r.pose.theta, r.score, r.points);
        resume_motion();
        return;
    }
    char desc[200];
    std::snprintf(desc, sizeof desc, "scan match failed near hint (%.2f, %.2f, %.2f): score %.2f < %.2f, %d points",
                  loc_hint_->x, loc_hint_->y, loc_hint_->theta, r.score, match_params.min_score, r.points);
    errors_.push_back(ErrorInfo{"LOCALIZATION_FAILED", ErrorLevel::WARNING, desc});
    localization_ = LocalizationState::UNLOCALIZED;
    loc_hint_.reset();
    log::warning("[%s] %s -- still UNLOCALIZED, send a better hint", robot_id.c_str(), desc);
}

bool OrderExecutor::force_relocalize(double x, double y, double theta) {
    docked_.reset();  // 다른 곳으로 옮겼으니 도킹은 풀린다
    trail_.clear();
    obstacle_memory.clear();
    clear_order();
    kinematics.emergency_stop();
    kinematics.set_pose(x, y, &theta);
    log::warning("[%s] force relocalized: (%.2f, %.2f, %.2f)", robot_id.c_str(), x, y, theta);
    // 벽/미탐색에서 주행 가능한 곳으로 빠져나왔으면 위치 때문에 난 오류(NO_PATH, COLLISION)를 푼다.
    // 다른 오류(배터리 등)는 그대로 둔다. 여전히 주행 불가 위치면 오류도 그대로다.
    if (map == nullptr || map->is_free(x, y)) {
        size_t n = std::erase_if(errors_, [](const ErrorInfo& e) {
            return e.error_type == "NO_PATH" || e.error_type == "COLLISION";
        });
        if (n) log::info("[%s] relocalized onto a free cell: cleared %zu position error(s)", robot_id.c_str(), n);
    } else {
        log::warning("[%s] relocalized position is not drivable: orders will fail with NO_PATH", robot_id.c_str());
    }
    // 참 자세를 옮겼고 추정도 그 자세에서 시작한다 (teleport 가 보정 오프셋을 지운다) -> 바로 위치를 안다
    std::erase_if(errors_, [](const ErrorInfo& e) { return e.error_type == "LOCALIZATION_FAILED"; });
    localization_ = LocalizationState::LOCALIZED;
    loc_score_ = 1.0;
    loc_hint_.reset();
    physics->set_tracking(true);
    return true;
}

bool OrderExecutor::sim_teleport(double x, double y, double theta, const std::string& map_uid) {
    if (!map_uid.empty() && map_uid != current_map_uid_) {
        log::warning("[%s] teleport ignored: for map %s but current map is %s", robot_id.c_str(), map_uid.c_str(),
                     current_map_uid_.empty() ? "(none)" : current_map_uid_.c_str());
        return false;
    }
    docked_.reset();
    obstacle_memory.clear();
    clear_order();
    kinematics.emergency_stop();
    kinematics.set_pose(x, y, &theta);
    // 엘리베이터가 옮겼다: 몸은 거기 있지만 로봇은 모른다
    if (require_localization) set_unlocalized("moved by elevator (teleport)");
    std::erase_if(errors_, [](const ErrorInfo& e) {
        return e.error_type == "NO_PATH" || e.error_type == "COLLISION" || e.error_type == "LOCALIZATION_FAILED";
    });
    log::warning("[%s] teleported: (%.2f, %.2f, %.2f)", robot_id.c_str(), x, y, theta);
    return true;
}

std::vector<std::pair<double, double>> OrderExecutor::node_tail(const OrderNode& n) const {
    std::vector<std::pair<double, double>> tail;
    if (!n.action) return tail;
    auto t = n.action->action_type;
    if (t == ActionType::DOCK || t == ActionType::PARK) tail.emplace_back(n.position.x, n.position.y);  // 접근점 -> 진입 완료 자세
    else if (t == ActionType::STRAIGHT) {
        double d = param_double(n.action->params, "distance", 0.0);
        tail.emplace_back(n.position.x + d * std::cos(n.position.theta), n.position.y + d * std::sin(n.position.theta));
    }
    return tail;
}

std::optional<NavigationDebug> OrderExecutor::take_navigation(long long header_id, double timestamp) {
    NavigationDebug nav;
    nav.header_id = header_id;
    nav.timestamp = timestamp;
    nav.robot_id = robot_id;
    nav.order_id = order_id_;
    nav.current_index = current_index_;
    nav.plan_radius = std::min(local_planner.config.radius, sensor_range);
    nav.plan_rate = local_plan_rate;
    nav.detour_active = detour_active_;

    // Global = 지금 향하는 노드 하나까지의 정상 경로. 움직이는 구간이 없으면(액션 중, 노드 대기) 비어 있다.
    if (!order_id_.empty() && current_index_ < (int)nodes_.size() && !segment_.empty() && !leg_nominal_.empty()) {
        nav.status = "READY";
        nav.global_path = leg_nominal_;
        for (auto& p : node_tail(nodes_[current_index_]))
            if (std::hypot(p.first - nav.global_path.back().first, p.second - nav.global_path.back().second) > 1e-6)
                nav.global_path.push_back(p);
    }
    nav.version = nav_version_;

    // 우회 경로가 정상 경로에 다시 붙는 지점 = 정상 경로에서 마지막으로 벗어난 점의 다음 점
    if (detour_active_ && leg_nominal_.size() >= 2) {
        const auto& lp = kinematics.get_state().local_path;
        auto off_nominal = [&](const std::pair<double, double>& p) {
            double best = 1e9;
            for (size_t k = 0; k + 1 < leg_nominal_.size(); ++k) {
                auto [ax, ay] = leg_nominal_[k];
                auto [bx, by] = leg_nominal_[k + 1];
                double dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
                double t = L2 > 1e-12 ? std::clamp(((p.first - ax) * dx + (p.second - ay) * dy) / L2, 0.0, 1.0) : 0.0;
                best = std::min(best, std::hypot(p.first - (ax + t * dx), p.second - (ay + t * dy)));
            }
            return best > 0.10;
        };
        int last_off = -1;
        for (int k = 0; k < (int)lp.size(); ++k) if (off_nominal(lp[k])) last_off = k;
        if (last_off >= 0 && last_off + 1 < (int)lp.size()) {
            nav.has_local_goal = true;
            nav.local_goal_x = lp[last_off + 1].first;
            nav.local_goal_y = lp[last_off + 1].second;
        }
    }

    char sig[256];
    std::snprintf(sig, sizeof sig, "%s|%d|%d|%s|%d|%d|%.1f,%.1f", nav.order_id.c_str(), nav.current_index, nav.version,
                  nav.status.c_str(), (int)nav.detour_active, (int)nav.has_local_goal,
                  nav.has_local_goal ? nav.local_goal_x : 0.0, nav.has_local_goal ? nav.local_goal_y : 0.0);
    const bool changed = nav_sig_ != sig;
    if (changed && sim_time_ - nav_sent_at_ < 0.2) return std::nullopt;  // 변경이 잦아도 5 Hz 까지만
    if (!changed && sim_time_ - nav_sent_at_ < 5.0) return std::nullopt;  // 하트비트 (retained 라 재접속은 브로커가 해 준다)
    nav_sig_ = sig;
    nav_sent_at_ = sim_time_;
    return nav;
}

PhysicsDebug OrderExecutor::build_physics(long long header_id, double timestamp) const {
    PhysicsDebug d;
    d.header_id = header_id;
    d.timestamp = timestamp;
    d.robot_id = robot_id;
    d.sim_time = sim_time_;
    d.state = to_string(state());
    if (sub_state_ && state() == RobotState::BUSY) d.sub_state = to_string(*sub_state_);
    if (straight_) d.action = "STRAIGHT_MOTION";
    if (acting_) d.action = to_string(acting_->action_type);

    WorldTelemetry w = physics->telemetry();
    d.x = w.x; d.y = w.y; d.theta = w.theta;
    d.odom_x = w.odom_x; d.odom_y = w.odom_y; d.odom_theta = w.odom_theta;
    d.est_x = w.est_x; d.est_y = w.est_y; d.est_theta = w.est_theta;
    const LocalizerParams& lp = physics->localization();
    d.loc_rate = lp.rate_hz; d.loc_sigma_xy = lp.sigma_xy; d.loc_sigma_theta = lp.sigma_theta;
    d.loc_gain = lp.gain; d.loc_dropout = lp.dropout;
    d.loc_corrections = w.loc_corrections; d.loc_dropouts = w.loc_dropouts;
    d.loc_step_xy = w.loc_step_xy; d.loc_step_theta = w.loc_step_theta;
    d.v_fwd = w.v_fwd; d.v_lat = w.v_lat; d.yaw_rate = w.yaw_rate;
    for (int i = 0; i < 2; ++i) {
        d.wheel_w[i] = w.wheel_w[i];
        d.wheel_cmd[i] = w.wheel_cmd[i];
        d.slip[i] = w.slip[i];
    }
    d.cmd_v = w.cmd_v; d.cmd_w = w.cmd_w;
    d.wall_force = w.wall_force;
    d.ghost = w.ghost;
    d.collided = kinematics.collided();
    d.width = robot_width;
    d.length = robot_length;
    d.map_id = current_map_uid_;
    d.at_rest = physics->at_rest();
    d.straight = kinematics.straight_active();

    const RobotSpec& spec = physics->spec();
    d.friction = spec.friction;
    d.mass = spec.mass;
    d.wheel_radius = spec.wheel_radius;
    d.track = physics->track();
    d.max_wheel_torque = spec.max_wheel_torque;
    d.max_velocity = kinematics.max_velocity;
    d.max_acceleration = kinematics.max_acceleration;

    auto k = kinematics.get_state();
    d.path_points = (int)k.local_path.size();
    double px = w.x, py = w.y;
    for (auto& [x, y] : k.local_path) {
        d.path_remaining += std::hypot(x - px, y - py);
        px = x;
        py = y;
    }
    if (!k.local_path.empty()) {
        d.has_goal = true;
        d.goal_x = k.local_path.back().first;
        d.goal_y = k.local_path.back().second;
    }
    return d;
}

// PICK 이 끝나면 싣고 DROP 이 끝나면 내린다. State.loads 로 보고해 FMS 가 장부와 대조한다.
void OrderExecutor::update_loads(const Action& action) {
    if (!action.payload_id || action.payload_id->empty()) return;
    if (action.action_type == ActionType::PICK) {
        for (const auto& l : loads_) if (l.payload_id == *action.payload_id) return;
        // 비어 있는 가장 낮은 칸 번호를 쓴다.
        for (int n = 1;; ++n) {
            const std::string tray = "T" + std::to_string(n);
            bool used = false;
            for (const auto& l : loads_) if (l.tray == tray) { used = true; break; }
            if (!used) { loads_.push_back(LoadInfo{tray, *action.payload_id}); break; }
        }
    } else if (action.action_type == ActionType::DROP) {
        for (auto it = loads_.begin(); it != loads_.end(); ++it)
            if (it->payload_id == *action.payload_id) { loads_.erase(it); break; }
    }
    battery.loads = (int)loads_.size();   // 적재 중 주행 소모 증가 (--battery-load-factor)
}

State OrderExecutor::build_state(long long header_id, double timestamp) const {
    auto k = kinematics.get_state();
    State s;
    s.header_id = header_id;
    s.timestamp = timestamp;
    s.robot_id = robot_id;
    s.state = state();
    s.sub_state = (s.state == RobotState::BUSY) ? sub_state_ : std::nullopt;
    s.mode = mode_;
    s.paused = paused_;
    s.pause_source = pause_source_;
    // POSE_NOISE 는 보고 위치에만 더한다 (주행 제어는 원래 추정으로 돈다)
    s.pose = Pose{std::round((k.x + pose_noise_x_) * 10000) / 10000, std::round((k.y + pose_noise_y_) * 10000) / 10000,
                  std::round(k.theta * 10000) / 10000};
    s.velocity = std::round(k.velocity * 10000) / 10000;
    s.width = robot_width;
    s.length = robot_length;
    for (auto& [x, y] : k.local_path)
        s.local_path.push_back(Point{std::round(x * 10000) / 10000, std::round(y * 10000) / 10000});
    if (!current_map_uid_.empty()) {
        s.map_id = current_map_uid_;
        s.map_version = current_map_version_;
    }
    s.localization = localization_;
    s.localization_score = std::round(loc_score_ * 1000) / 1000;
    s.last_node_id = last_node_id_;
    s.last_node_sequence_id = last_node_sequence_id_;
    s.order_id = order_id_.empty() ? std::nullopt : std::optional(order_id_);
    s.order_update_id = order_update_id_;
    for (int i = current_index_; i < (int)nodes_.size(); ++i) {
        auto& n = nodes_[i];
        s.node_states.push_back(NodeProgress{n.node_id, n.sequence_id, n.released});
    }
    for (auto& [aid, st] : action_states_) s.action_states.push_back(ActionProgress{aid, st});
    s.battery = battery.info();
    s.errors = errors_;
    s.loads = loads_;
    for (auto& o : last_detected_)
        s.detected_obstacles.push_back(ObstacleInfo{std::round(o.x * 10000) / 10000,
                                                      std::round(o.y * 10000) / 10000, o.width, o.height});
    return s;
}

}  // namespace fms
