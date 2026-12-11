// 로봇 클라이언트 진입점 (robot_client/main.py 포팅)
// 프로세스 1개 = 로봇 1대. --gui 는 Qt Widgets 로컬 제어판을 띄운다 (robot_client/gui.py
// 의 1:1 포팅, gui.cpp). Tk/Qt 둘 다 메인스레드에서 돌아야 하므로, --gui 일 때는
// tick/MQTT 루프를 백그라운드 스레드로 보내고 메인 스레드가 Qt 이벤트루프를 돈다
// (Python 쪽과 동일한 스레드 모델).
#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <thread>

#include "clock.hpp"
#include "comm.hpp"
#include "command_queue.hpp"
#include "executor.hpp"
#include "gui.hpp"
#include "log.hpp"
#include "map_model.hpp"
#include "map_sync.hpp"

using namespace fms;

namespace {

std::atomic<bool>* g_stop_flag = nullptr;
void handle_signal(int) { if (g_stop_flag) g_stop_flag->store(true); }

struct Args {
    std::string id;
    std::string host = "localhost";
    int port = 1883;
    double x = 0.0, y = 0.0, theta = 0.0;
    std::optional<std::string> map;
    std::string map_cache = "map_cache";
    double robot_width = 0.5, robot_length = 0.7;
    double max_velocity = 1.2, max_acceleration = 0.6;
    double battery = 100.0;
    double battery_low = 20.0, battery_critical = 5.0;
    // 배터리 소모 모델 (battery.hpp). 기본값은 예전 공식과 같다.
    double battery_idle_drain = 0.01, battery_move_drain = 0.05;   // %/s
    double battery_charge_rate = 1.0;                               // 충전 중 %/s
    double battery_accel_drain = 0.0;    // 최대 가감속일 때 더하는 %/s
    double battery_load_factor = 0.0;    // 적재물 1개당 주행 소모 증가 비율
    double battery_variation = 0.0;      // 로봇 개체 편차 표준편차 (0.08 = ±8 %), seed 와 ID 로 고정
    bool require_localization = false;  // true: UNLOCALIZED 로 시작 (INIT_POSITION 힌트가 있어야 주행)
    std::optional<long long> seed;
    double speed_noise = 0.05;
    std::string log_level = "INFO";
    bool gui = false;
    bool path_refine = false;
    double local_plan_radius = 5.0;       // 로컬 계획(장애물 우회) 반경 (m)
    double predict_time = 0.0;            // 다른 로봇 이동 예측 시간 (s, 0=끔, EXT-09)
    double safety_margin = 0.05;          // 안전 영역 = 몸체 + 사방 이 여유 (m, 0=후진 끔)
    double backoff_distance = 0.3;        // 안전 영역에 장애물이 들어오면 후진할 거리 (m)
    double closing_horizon = 3.0;         // 다른 로봇과 이 시간 안에 겹칠 것이면 선다 (s, 0=끔)
    double yield_after = 6.0;             // 정면으로 마주 선 채 이만큼 지나면 ID 가 큰 쪽이 양보 (s, 0=끔)
    double local_plan_rate = 5.0;         // 로컬 계획 주기 (Hz)
    double obstacle_memory = 30.0;        // 범위 밖 정지 장애물 기억 시간 (s, 0=끔)
    double obstacle_memory_max = 300.0;   // 적응형 최대
    double time_scale = 1.0;              // 시간 배속 (1 = 실시간). 시험/장시간 주행용
    bool robot_detect = true;             // 다른 로봇을 장애물로 인식 (fms/v1/+/physics 구독)
    bool world_obstacles = true;          // 월드 장애물 (sim/v1/world/obstacles/+ 구독)
    bool smooth_path = true;              // 곡선 주행 (코너 Bézier + Pure Pursuit)
    bool center_path = true;              // 복도 중앙 주행 (A* 벽 근접 페널티)
    double center_weight = 6.0, center_reach = 1.5;
    double friction = 0.8;                // 바퀴-바닥 마찰계수 (물리)
    double mass = 60.0;                   // 로봇 질량 kg (물리)
    std::optional<std::string> record;    // 학습/분석용 기록 폴더
    // 위치추정 보정 (라이다 시뮬레이션). 기본 켜짐. --loc-rate 0 이면 순수 오도메트리
    LocalizerParams loc;

    double sensor_range = 3.0;
    std::optional<Zone> obstacle_zone;
    std::optional<std::pair<ZoneSide, ZoneSide>> obstacle_sides;
    double obstacle_spawn_interval = 5.0;
    int obstacle_max_count = 3;
    double obstacle_width = 0.4, obstacle_height = 0.4, obstacle_speed = 0.5;
    std::optional<long long> obstacle_seed;
};

Zone parse_zone(const std::string& text) {
    std::vector<double> parts;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ',')) parts.push_back(std::stod(item));
    if (parts.size() != 4) throw std::runtime_error("--obstacle-zone must be XMIN,YMIN,XMAX,YMAX");
    return Zone{parts[0], parts[1], parts[2], parts[3]};
}

std::pair<ZoneSide, ZoneSide> parse_sides(const std::string& text) {
    auto dash = text.find('-');
    if (dash == std::string::npos || dash == 0 || dash + 1 >= text.size())
        throw std::runtime_error("--obstacle-sides must be ENTRY-EXIT (e.g. 3-1)");
    return {zone_side_from_char(text[0]), zone_side_from_char(text[dash + 1])};
}

bool parse_args(int argc, char** argv, Args& a) {
    auto next = [&](int& i) -> std::string {
        if (i + 1 >= argc) throw std::runtime_error(std::string("missing value for: ") + argv[i]);
        return argv[++i];
    };
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--id") a.id = next(i);
        else if (k == "--host") a.host = next(i);
        else if (k == "--port") a.port = std::stoi(next(i));
        else if (k == "--x") a.x = std::stod(next(i));
        else if (k == "--y") a.y = std::stod(next(i));
        else if (k == "--theta") a.theta = std::stod(next(i));
        else if (k == "--map") a.map = next(i);
        else if (k == "--map-cache") a.map_cache = next(i);
        else if (k == "--robot-width") a.robot_width = std::stod(next(i));
        else if (k == "--robot-length") a.robot_length = std::stod(next(i));
        else if (k == "--max-velocity") a.max_velocity = std::stod(next(i));
        else if (k == "--max-acceleration") a.max_acceleration = std::stod(next(i));
        else if (k == "--battery") a.battery = std::stod(next(i));
        else if (k == "--require-localization") a.require_localization = true;
        else if (k == "--battery-low") a.battery_low = std::stod(next(i));
        else if (k == "--battery-critical") a.battery_critical = std::stod(next(i));
        else if (k == "--battery-idle-drain") a.battery_idle_drain = std::stod(next(i));
        else if (k == "--battery-move-drain") a.battery_move_drain = std::stod(next(i));
        else if (k == "--battery-charge-rate") a.battery_charge_rate = std::stod(next(i));
        else if (k == "--battery-accel-drain") a.battery_accel_drain = std::stod(next(i));
        else if (k == "--battery-load-factor") a.battery_load_factor = std::stod(next(i));
        else if (k == "--battery-variation") a.battery_variation = std::stod(next(i));
        else if (k == "--seed") a.seed = std::stoll(next(i));
        else if (k == "--speed-noise") a.speed_noise = std::stod(next(i));
        else if (k == "--log-level") a.log_level = next(i);
        else if (k == "--gui") a.gui = true;
        else if (k == "--path-refine") a.path_refine = true;
        else if (k == "--local-plan-radius") a.local_plan_radius = std::stod(next(i));
        else if (k == "--predict-time") a.predict_time = std::stod(next(i));
        else if (k == "--safety-margin") a.safety_margin = std::stod(next(i));
        else if (k == "--backoff-distance") a.backoff_distance = std::stod(next(i));
        else if (k == "--yield-after") a.yield_after = std::stod(next(i));
        else if (k == "--closing-horizon") a.closing_horizon = std::stod(next(i));
        else if (k == "--local-plan-rate") a.local_plan_rate = std::stod(next(i));
        else if (k == "--obstacle-memory") a.obstacle_memory = std::stod(next(i));
        else if (k == "--obstacle-memory-max") a.obstacle_memory_max = std::stod(next(i));
        else if (k == "--no-robot-detect") a.robot_detect = false;
        else if (k == "--no-world-obstacles") a.world_obstacles = false;
        else if (k == "--time-scale") {
            a.time_scale = std::stod(next(i));
            if (!(a.time_scale > 0)) throw std::runtime_error("--time-scale must be > 0");
        }
        else if (k == "--no-smooth-path") a.smooth_path = false;
        else if (k == "--no-center-path") a.center_path = false;
        else if (k == "--center-weight") a.center_weight = std::stod(next(i));
        else if (k == "--center-reach") a.center_reach = std::stod(next(i));
        else if (k == "--friction") a.friction = std::stod(next(i));
        else if (k == "--mass") a.mass = std::stod(next(i));
        else if (k == "--record") a.record = next(i);
        else if (k == "--loc-rate") a.loc.rate_hz = std::stod(next(i));
        else if (k == "--loc-noise-xy") a.loc.sigma_xy = std::stod(next(i));
        else if (k == "--loc-noise-theta") a.loc.sigma_theta = std::stod(next(i));
        else if (k == "--loc-gain") a.loc.gain = std::stod(next(i));
        else if (k == "--loc-dropout") a.loc.dropout = std::stod(next(i));
        else if (k == "--sensor-range") a.sensor_range = std::stod(next(i));
        else if (k == "--obstacle-zone") a.obstacle_zone = parse_zone(next(i));
        else if (k == "--obstacle-sides") a.obstacle_sides = parse_sides(next(i));
        else if (k == "--obstacle-spawn-interval") a.obstacle_spawn_interval = std::stod(next(i));
        else if (k == "--obstacle-max-count") a.obstacle_max_count = std::stoi(next(i));
        else if (k == "--obstacle-width") a.obstacle_width = std::stod(next(i));
        else if (k == "--obstacle-height") a.obstacle_height = std::stod(next(i));
        else if (k == "--obstacle-speed") a.obstacle_speed = std::stod(next(i));
        else if (k == "--obstacle-seed") a.obstacle_seed = std::stoll(next(i));
        else if (k == "-h" || k == "--help") {
            std::cout <<
                "AMR robot client (C++)\n"
                "  --id ID (required) --host H --port P --x --y --theta --map PATH\n"
                "  --map-cache DIR (SET_MAP 번들 저장 위치, 기본 map_cache)\n"
                "  --robot-width --robot-length --max-velocity --max-acceleration --battery\n"
                "  --battery-low P (기본 20, WARNING LOW_BATTERY) --battery-critical P (기본 5, FATAL + DOCK 오더만)\n"
                "  --battery-idle-drain R (%/s, 기본 0.01) --battery-move-drain R (%/s at 최대속도, 기본 0.05)\n"
                "  --battery-charge-rate R (충전 중 %/s, 기본 1.0)\n"
                "  --battery-accel-drain R (%/s at 최대 가감속, 기본 0) --battery-load-factor F (적재물 1개당 주행 소모 +F, 기본 0)\n"
                "  --battery-variation S (개체 편차 표준편차, 기본 0. --seed 와 ID 로 고정, 0.7~1.3 배로 자름)\n"
                "  --require-localization (UNLOCALIZED 로 시작, INIT_POSITION 힌트/제어판 전에는 오더 거절. 기본은 시작 자세에서 바로 LOCALIZED)\n"
                "  --seed N --speed-noise R --log-level LV --gui\n"
                "  --no-robot-detect (다른 로봇을 장애물로 인식하지 않는다. 기본은 인식: 서로 피하고, 부딪히면 COLLISION)\n"
                "  --no-world-obstacles (뷰어/도구가 놓은 월드 장애물 sim/v1/world/obstacles 를 무시한다)\n"
                "  --time-scale N (시간 배속, 기본 1 = 실시간. 같이 도는 로봇은 같은 값이어야 한다. FMS 연동 때는 1)\n"
                "  --path-refine (A* 경로를 PSO 로 다듬기, 기본 꺼짐)\n"
                "  --local-plan-radius M (장애물 우회 계획 반경, 기본 5) --local-plan-rate HZ (기본 5)\n"
                "  --predict-time SEC (다른 로봇이 진행 방향으로 SEC 초 동안 갈 자리도 피한다, 기본 0 = 끔. 동시 교차용)\n"
                "  --safety-margin M (몸체보다 사방 M 큰 안전 영역 앞쪽에 장애물이 들어오면 후진, 기본 0.05, 0 = 끔)\n"
                "  --backoff-distance M (그때 후진할 거리, 기본 0.3. 뒤가 막히면 갈 수 있는 만큼만)\n"
                "  --closing-horizon SEC (다른 로봇이 지금 방향·속도로 오면 SEC 초 안에 겹칠 때 선다. 둘 다 달리면 ID 가 큰 쪽이 선다. 기본 3, 0 = 끔)\n"
                "  --yield-after SEC (다른 로봇과 정면으로 막혀 SEC 초 서 있으면 ID 가 큰 쪽이 지나온 길로 물러나 양보, 기본 6, 0 = 끔)\n"
                "  --obstacle-memory SEC (범위 밖 정지 장애물 기억, 기본 30, 0=끔. 같은 자리에서 다시 보이면 2배) --obstacle-memory-max SEC (기본 300)\n"
                "  --no-smooth-path (곡선 주행 끄기 = 코너마다 정지·회전, 비교용)\n"
                "  --no-center-path (복도 중앙 주행 끄기 = 최단 경로) --center-weight W (기본 6) --center-reach M (기본 1.5)\n"
                "  --friction MU (바퀴-바닥 마찰계수, 기본 0.8. 낮으면 슬립이 생긴다) --mass KG (기본 60)\n"
                "  --loc-rate HZ (라이다 위치보정 주기, 기본 5. 0 이면 보정 없는 순수 오도메트리)\n"
                "  --loc-noise-xy M (기본 0.02) --loc-noise-theta RAD (기본 0.01) --loc-gain K (기본 0.15) --loc-dropout P (기본 0.05)\n"
                "  --record DIR (tick 마다 실제/오도메트리/바퀴/슬립 등을 CSV 로 기록)\n"
                "  --sensor-range --obstacle-zone XMIN,YMIN,XMAX,YMAX --obstacle-sides E-X\n"
                "  --obstacle-spawn-interval --obstacle-max-count --obstacle-width --obstacle-height\n"
                "  --obstacle-speed --obstacle-seed\n";
            return false;
        } else {
            throw std::runtime_error("unknown option: " + k);
        }
    }
    if (a.id.empty()) throw std::runtime_error("--id is required");
    return true;
}

// python random.Random(f"{seed}-{id}") 와 동일한 시퀀스는 안 나온다 (PRNG 알고리즘이
// 다름). 대신 "같은 문자열 시드 -> 같은 결과" 재현성만 C++ 쪽에서 자체적으로 보장한다.
unsigned seed_from_string(const std::string& s) {
    return (unsigned)(std::hash<std::string>{}(s) & 0xffffffffu);
}

// GUI 가 큐에 넣은 명령을 tick 루프 스레드에서 실제로 실행한다 (main.py 의
// _dispatch_gui_command 포팅). exec_mutex 는 호출자가 이미 잠근 상태로 들어온다.
void dispatch_gui_command(OrderExecutor& exec, RobotComm& comm, MapSync& map_sync, const GuiCommand& cmd) {
    std::visit(
        [&](auto&& c) {
            using T = std::decay_t<decltype(c)>;
            if constexpr (std::is_same_v<T, CmdMove>) {
                static std::atomic<long long> seq{0};
                Order order;
                order.header_id = 1;
                order.robot_id = exec.robot_id;
                order.order_id = "GUI-" + std::to_string(++seq);
                order.order_update_id = 0;
                OrderNode n;
                n.node_id = "N0"; n.sequence_id = 0; n.released = true;
                n.position = Pose{c.x, c.y, 0.0};
                order.nodes.push_back(n);
                if (!exec.accept_order(order))
                    log::warning("[%s] GUI move command rejected (another order active or state mismatch)",
                                 exec.robot_id.c_str());
            } else if constexpr (std::is_same_v<T, CmdResyncMap>) {
                map_sync.retry_last();
            } else if constexpr (std::is_same_v<T, CmdRelocalize>) {
                exec.force_relocalize(c.x, c.y, c.theta);
            } else if constexpr (std::is_same_v<T, CmdLocalizeHint>) {
                exec.localize_hint(c.x, c.y, c.theta);
            } else if constexpr (std::is_same_v<T, CmdPressStart>) {
                exec.press_start();
            } else if constexpr (std::is_same_v<T, CmdPressStop>) {
                exec.press_stop();
            } else if constexpr (std::is_same_v<T, CmdEstop>) {
                exec.set_estop(c.latched);
            } else if constexpr (std::is_same_v<T, CmdMode>) {
                exec.set_mode(c.mode);
            } else if constexpr (std::is_same_v<T, CmdConfigure>) {
                if (exec.state() != RobotState::IDLE) {
                    log::warning("[%s] settings change rejected: not IDLE (%s)", exec.robot_id.c_str(),
                                 to_string(exec.state()).c_str());
                    return;
                }
                exec.robot_width = c.robot_width;
                exec.robot_length = c.robot_length;
                exec.kinematics.max_velocity = c.max_velocity;
                exec.kinematics.max_acceleration = c.max_acceleration;
                exec.kinematics.max_deceleration = c.max_acceleration;
                exec.battery.max_velocity = c.max_velocity;
                exec.sensor_range = c.sensor_range;
                exec.apply_robot_geometry(c.friction, c.mass);
                if (c.robot_id != exec.robot_id) {
                    comm.rebind_id(c.robot_id);
                    exec.robot_id = c.robot_id;
                }
                log::info("[%s] GUI settings applied: size=%.2fx%.2f max_velocity=%.3f max_acceleration=%.3f "
                          "sensor_range=%.2f friction=%.2f mass=%.1f",
                          exec.robot_id.c_str(), exec.robot_width, exec.robot_length, c.max_velocity,
                          c.max_acceleration, c.sensor_range, c.friction, c.mass);
            } else if constexpr (std::is_same_v<T, CmdSetBattery>) {
                exec.battery.charge = std::max(0.0, std::min(100.0, c.charge));
                log::info("[%s] GUI debug: battery set to %.0f%%", exec.robot_id.c_str(), exec.battery.charge);
            }
        },
        cmd);
}

}  // namespace

int main(int argc, char** argv) {
    Args args;
    try {
        if (!parse_args(argc, argv, args)) return 0;
    } catch (const std::exception& e) {
        std::cerr << "argument error: " << e.what() << "\n";
        return 1;
    }
    log::set_level(args.log_level);

    unsigned speed_seed = seed_from_string(args.seed ? (std::to_string(*args.seed) + "-" + args.id)
                                                       : (args.id + "-nondeterministic"));
    std::mt19937 speed_rng(speed_seed);
    std::uniform_real_distribution<double> noise_dist(-args.speed_noise, args.speed_noise);
    double max_velocity = args.max_velocity * (1.0 + noise_dist(speed_rng));

    std::optional<MapModel> map_model;
    if (args.map) {
        try {
            map_model = MapModel::load(*args.map);
        } catch (const std::exception& e) {
            log::error("[%s] failed to load map: %s", args.id.c_str(), e.what());
            return 1;
        }
        // 시작 위치가 벽/미탐색 위여도 실행은 한다. 오더를 받으면 경로계획이 NO_PATH 로 실패하고,
        // 강제 위치지정(force_relocalize)으로 주행 가능한 곳에 옮기면 그 오류가 풀린다.
        CellType cell = map_model->cell_at(args.x, args.y);
        if (!drivable(cell)) {
            log::warning("[%s] start position (%.2f, %.2f) is not drivable (%s) -- starting anyway; "
                         "orders will fail with NO_PATH until the robot is relocalized onto a free cell",
                         args.id.c_str(), args.x, args.y, cell == CellType::OCCUPIED ? "OCCUPIED" : "UNKNOWN");
        } else {
            log::info("[%s] map check passed (path planning + collision detection enabled)", args.id.c_str());
        }
    }

    unsigned obstacle_seed = seed_from_string(
        args.obstacle_seed ? (std::to_string(*args.obstacle_seed) + "-" + args.id) : (args.id + "-obstacle"));
    DynamicObstacleField obstacle_field(obstacle_seed);
    if (args.obstacle_zone) {
        obstacle_field.configure_zone(*args.obstacle_zone, args.obstacle_sides, args.obstacle_spawn_interval,
                                       args.obstacle_max_count, args.obstacle_width, args.obstacle_height,
                                       args.obstacle_speed);
    }

    BatterySim battery(args.battery, args.battery_idle_drain, args.battery_move_drain, args.battery_charge_rate, max_velocity);
    battery.max_acceleration = args.max_acceleration;
    battery.accel_drain = args.battery_accel_drain;
    battery.load_factor = args.battery_load_factor;
    if (args.battery_variation > 0) {
        std::mt19937 battery_rng(seed_from_string((args.seed ? std::to_string(*args.seed) : std::string("x")) + "-"
                                                  + args.id + "-battery"));
        std::normal_distribution<double> eff(1.0, args.battery_variation);
        battery.efficiency = std::clamp(eff(battery_rng), 0.7, 1.3);
    }
    log::info("[%s] battery model: idle %.3f move %.3f accel %.3f load x%.2f efficiency %.3f (%%/s)", args.id.c_str(),
              battery.idle_drain, battery.move_drain, battery.accel_drain, battery.load_factor, battery.efficiency);
    OrderExecutor executor(args.id, args.x, args.y, args.theta, max_velocity, args.max_acceleration,
                            battery, map_model ? &*map_model : nullptr, args.robot_width, args.robot_length,
                            std::move(obstacle_field), args.sensor_range);

    executor.require_localization = args.require_localization;
    executor.battery_low = args.battery_low;
    executor.battery_critical = args.battery_critical;
    {
        RobotSpec spec = executor.physics->spec();
        spec.friction = args.friction;
        spec.mass = args.mass;
        executor.physics->set_spec(spec);
        LocalizerParams lp = args.loc;
        lp.seed = seed_from_string(args.seed ? (std::to_string(*args.seed) + "-" + args.id + "-loc") : (args.id + "-loc"));
        executor.physics->set_localization(lp);
        executor.lidar_rng.seed(seed_from_string(args.seed ? (std::to_string(*args.seed) + "-" + args.id + "-lidar")
                                                           : (args.id + "-lidar")));
    }
    executor.fault_rng.seed(seed_from_string(args.seed ? (std::to_string(*args.seed) + "-" + args.id + "-fault")
                                                       : (args.id + "-fault")));
    if (args.require_localization) {
        // 켜자마자는 자기 위치를 모른다. 위치 힌트(INIT_POSITION / 제어판) 또는 강제 로컬라이징이 있어야 주행한다
        log::warning("[%s] started UNLOCALIZED: give a pose hint (INIT_POSITION or control panel) before driving",
                     args.id.c_str());
    } else {
        // 기본: 시작 자세를 이미 안다 (추정 = 시작 자세, 위치추정 보정 켜짐)
        executor.force_relocalize(args.x, args.y, args.theta);
    }
    if (args.record) {
        char meta[1024];
        std::snprintf(meta, sizeof meta,
                      "{\"robot_id\": \"%s\", \"map\": \"%s\", \"width\": %.3f, \"length\": %.3f, "
                      "\"mass\": %.1f, \"wheel_radius\": %.3f, \"track\": %.3f, \"friction\": %.3f, "
                      "\"max_wheel_torque\": %.1f, \"max_velocity\": %.3f, \"max_acceleration\": %.3f, "
                      "\"physics_timestep\": 0.002, \"tick_period\": 0.05, \"seed\": %lld, "
                      "\"start\": [%.3f, %.3f, %.3f]}",
                      args.id.c_str(), args.map ? args.map->c_str() : "", args.robot_width, args.robot_length,
                      executor.physics->spec().mass, executor.physics->spec().wheel_radius, executor.physics->track(),
                      args.friction, executor.physics->spec().max_wheel_torque, max_velocity, args.max_acceleration,
                      args.seed ? *args.seed : -1LL, args.x, args.y, args.theta);
        executor.recorder = std::make_unique<Recorder>(*args.record, args.id, meta);
        if (executor.recorder->ok()) log::info("[%s] recording to %s", args.id.c_str(), executor.recorder->path().c_str());
        else executor.recorder.reset();
    }

    executor.path_refine.enabled = args.path_refine;
    executor.smooth_enabled = args.smooth_path;
    executor.local_planner.config.radius = args.local_plan_radius;
    executor.predict_time = std::max(0.0, args.predict_time);
    executor.safety_margin = std::max(0.0, args.safety_margin);
    executor.backoff_distance = std::max(0.0, args.backoff_distance);
    executor.yield_after = std::max(0.0, args.yield_after);
    executor.closing_horizon = std::max(0.0, args.closing_horizon);
    executor.local_plan_rate = args.local_plan_rate;
    executor.obstacle_memory.config.base_ttl = args.obstacle_memory;
    executor.obstacle_memory.config.max_ttl = args.obstacle_memory_max;
    executor.centerline.enabled = args.center_path;
    executor.centerline.weight = args.center_weight;
    executor.centerline.reach = args.center_reach;
    executor.path_refine.seed = seed_from_string(args.seed ? (std::to_string(*args.seed) + "-" + args.id + "-refine")
                                                           : (args.id + "-refine"));

    // SET_MAP 다운로더. 워커 스레드가 번들을 받아오면 robot_loop 가 회수해 executor.map 을 교체한다.
    MapSync map_sync(args.map_cache, args.id);
    executor.map_sync = &map_sync;

    RobotComm comm(args.id, args.host, args.port);
    {
        // 로봇 사양 보고 (retained). FMS 가 지원 액션으로 후보를 거르고 점유 존 지원을 판정한다.
        Factsheet sheet;
        sheet.width = args.robot_width;
        sheet.length = args.robot_length;
        sheet.max_speed = args.max_velocity;
        sheet.actions = {ActionType::PICK, ActionType::DROP, ActionType::CHARGE, ActionType::WAIT,
                         ActionType::STRAIGHT, ActionType::DOCK, ActionType::PARK};
        comm.set_factsheet(sheet);
    }
    comm.enable_world(args.world_obstacles, args.robot_detect);
    std::atomic<bool> stop_flag{false};
    g_stop_flag = &stop_flag;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    // 브로커가 아직 없으면 끝내지 않고 기다린다 (1, 2, 4 .. 최대 10초 간격, QA D-11). 한 번 붙은 뒤의 끊김은
    // libmosquitto 가 스스로 다시 붙는다.
    for (double wait = 1.0; !comm.connect(); wait = std::min(wait * 2.0, 10.0)) {
        log::warning("[%s] broker connection failed (%s:%d) -- is mosquitto running? retrying in %.0f s", args.id.c_str(),
                     args.host.c_str(), args.port, wait);
        for (double t = 0; t < wait && !stop_flag; t += 0.1) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (stop_flag) return 0;
    }
    while (!comm.wait_until_connected(5.0)) {
        log::warning("[%s] broker not responding yet -- still waiting", args.id.c_str());
        if (stop_flag) {
            comm.disconnect();
            return 0;
        }
    }

    RealtimeClock clock;
    // 오더 수신 즉시 State 발행 (경로계획 전). robot_loop 가 exec_mutex 를 잡은 채 accept_order 를 부르므로 여기서 다시 잠그지 않는다.
    executor.on_order_received = [&]() {
        comm.publish_state(executor.build_state(comm.next_header_id(RobotComm::Topic::State), clock.now()));
    };
    constexpr double TICK_PERIOD = 0.05;
    constexpr double STATE_PERIOD = 0.2;
    Ticker ticker(clock, TICK_PERIOD, args.time_scale);  // 배속이면 벽시계로 더 자주 돌고 dt 는 시뮬 시간
    ticker.reset();

    log::info("[%s] started. initial pose=(%.2f, %.2f, %.2f) max_velocity=%.3f m/s", args.id.c_str(), args.x, args.y,
              args.theta, max_velocity);

    std::mutex exec_mutex;      // GUI 스레드와 tick 루프 스레드가 executor 를 공유할 때만 의미 있음
    CommandQueue command_queue;  // GUI -> tick 루프. --gui 아니면 아무도 안 채운다

    std::unique_ptr<MapModel> synced_map;  // map_sync 가 받아온 맵 (executor.map 이 여기를 가리킴)

    auto robot_loop = [&]() {
        double since_state = 0.0;
        while (!stop_flag) {
            double dt = ticker.next();
            if (stop_flag) break;
            std::lock_guard<std::mutex> lock(exec_mutex);  // gui 모드 아니면 경합 없어 사실상 공짜
            for (auto& msg : comm.drain()) {
                if (std::holds_alternative<Order>(msg)) executor.accept_order(std::get<Order>(msg));
                else if (std::holds_alternative<SimTeleport>(msg)) {
                    auto& t = std::get<SimTeleport>(msg);
                    executor.sim_teleport(t.x, t.y, t.theta, t.map_id);
                } else executor.handle_instant(std::get<InstantAction>(msg));
            }
            if (auto fail = map_sync.take_failure()) executor.report_map_sync_failed(fail->map_uid, fail->map_version, fail->error);
            if (auto ready = map_sync.take_ready()) {
                auto previous = std::move(synced_map);  // 교체 후 해제
                synced_map = std::move(ready->model);
                executor.set_map(synced_map.get(), ready->map_uid, ready->map_version);
            }
            while (auto cmd = command_queue.pop()) dispatch_gui_command(executor, comm, map_sync, *cmd);
            executor.sync_world(comm.snapshot_world(), comm.snapshot_peers());  // 월드 장애물 + 다른 로봇 (꺼져 있으면 빈 목록)
            executor.tick(dt);
            since_state += dt;
            if (auto nav = executor.take_navigation(comm.next_header_id(RobotComm::Topic::Navigation), clock.now())) comm.publish_navigation(*nav);
            comm.publish_physics(executor.build_physics(0, clock.now()));  // 뷰어 디버그 토픽: tick 마다 (20 Hz)
            if (since_state >= STATE_PERIOD) {
                // 남는 시간을 다음 주기로 넘긴다. 0 으로 되돌리면 tick 마다 쌓이는 초과분만큼 주기가 늘어
                // 5 Hz 설계가 평균 4.4 Hz 가 됐다 (QA D-28). 크게 밀렸으면(멈춤 등) 몰아서 보내지 않는다.
                since_state = since_state >= 2 * STATE_PERIOD ? 0.0 : since_state - STATE_PERIOD;
                comm.publish_state(executor.build_state(comm.next_header_id(RobotComm::Topic::State), clock.now()));
            }
        }
    };

    if (args.gui) {
        // Qt 는 메인스레드에서 돌아야 하므로 tick/MQTT 루프를 백그라운드로 보낸다
        // (robot_client/gui.py 와 동일한 스레드 모델).
        std::thread loop_thread(robot_loop);
        launch_gui(argc, argv, executor, exec_mutex, command_queue, map_sync, max_velocity,
                   args.max_acceleration, args.robot_width, args.robot_length, [&]() { stop_flag = true; });
        stop_flag = true;  // 창이 닫혔는데 on_close 가 아직 못 돌았을 경우 대비
        if (loop_thread.joinable()) loop_thread.join();
    } else {
        robot_loop();
    }

    log::info("[%s] shutting down", args.id.c_str());
    comm.disconnect();
    return 0;
}
