// FMS <-> Robot Client 통신 메시지 스키마 (C++ 포팅)
// common/schemas.py 의 1:1 대응. Pydantic 의 필드/검증 규칙을 그대로 옮긴다.
// JSON 표현은 Python 쪽과 완전히 호환되어야 한다 (같은 필드명, 같은 enum 문자열).
#pragma once

#include <cjson/cJSON.h>

#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace fms {

constexpr const char* PROTOCOL_VERSION = "1.0";

// 파싱/검증 실패. RobotComm 이 잡아서 메시지를 버리고 로그만 남긴다
// (comm.py 의 ValidationError 처리와 동일한 정책 — 이상한 메시지를 실행하느니
// 무시하는 쪽이 안전하다).
struct ValidationError : std::runtime_error {
    explicit ValidationError(const std::string& msg) : std::runtime_error(msg) {}
};

// =============================================================================
// Enum
// =============================================================================

enum class RobotState { IDLE, BUSY, CHARGING, ERROR, EMERGENCY };
enum class BusySubState { MOVING, WAITING, ACTING };
enum class OperatingMode { AUTO, MANUAL };
enum class PauseSource { LOCAL, FMS };
// STRAIGHT/DOCK/PARK 는 Action.params 가 필요하다 (Action::from_json 이 검증).
enum class ActionType { PICK, DROP, CHARGE, WAIT, STRAIGHT, DOCK, PARK };
enum class ActionStatus { WAITING, RUNNING, FINISHED, FAILED };
enum class ErrorLevel { WARNING, FATAL };
enum class ConnectionState { ONLINE, OFFLINE, CONNECTION_BROKEN };
// 위치를 아는가. UNLOCALIZED 면 주행/오더 수락을 안 한다 (시작 직후, 다른 맵으로 바뀐 직후).
// 위치 힌트(INIT_POSITION / 제어판)를 받으면 LOCALIZING 동안 스캔 매칭을 하고 LOCALIZED 또는 UNLOCALIZED 로 끝난다.
enum class LocalizationState { UNLOCALIZED, LOCALIZING, LOCALIZED };
enum class InstantActionType {
    CANCEL_ORDER, PAUSE, RESUME, RESET_ERROR, SET_MAP, INJECT_FAULT,
    INJECT_OBSTACLE, CLEAR_OBSTACLE, START_OBSTACLE_ZONE, STOP_OBSTACLE_ZONE,
    INIT_POSITION,  // 위치 힌트. params: x, y (필수), theta (기본 0), map_id (선택, 지금 맵 uid 와 다르면 무시)
    EMERGENCY_STOP, RELEASE_ESTOP,  // 원격 비상정지 / 해제 (params: reason 선택). 제어판 E-STOP 과 같은 래치 (SIM-09)
    CLEAR_FAULT,    // 점진 장애 해제 (params: fault 선택, 없으면 전부). INJECT_FAULT 점진 유형과 짝 (SIM-10)
};

std::string to_string(RobotState v);
std::string to_string(BusySubState v);
std::string to_string(OperatingMode v);
std::string to_string(PauseSource v);
std::string to_string(ActionType v);
std::string to_string(ActionStatus v);
std::string to_string(ErrorLevel v);
std::string to_string(ConnectionState v);
std::string to_string(LocalizationState v);
std::string to_string(InstantActionType v);

RobotState robot_state_from(const std::string& s);
BusySubState busy_sub_state_from(const std::string& s);
OperatingMode operating_mode_from(const std::string& s);
PauseSource pause_source_from(const std::string& s);
ActionType action_type_from(const std::string& s);
ActionStatus action_status_from(const std::string& s);
ErrorLevel error_level_from(const std::string& s);
ConnectionState connection_state_from(const std::string& s);
LocalizationState localization_state_from(const std::string& s);
InstantActionType instant_action_type_from(const std::string& s);

// =============================================================================
// 값 객체
// =============================================================================

struct Pose {
    double x = 0.0, y = 0.0;
    double theta = 0.0;  // -pi ~ pi
    cJSON* to_json() const;
};

// Action/InstantAction 의 params 값 (JSON float|str|bool)
using ParamValue = std::variant<double, std::string, bool>;
using Params = std::map<std::string, ParamValue>;

// params 헬퍼 (문자열/숫자 어느 쪽으로 와도 관대하게 읽는다 — tools/*.py 가 JSON
// number 로 보내는 값도, 문자열로 보내는 값도 있다)
double param_double(const Params& p, const std::string& key, double def);
std::string param_string(const Params& p, const std::string& key, const std::string& def);
inline bool param_has(const Params& p, const std::string& key) { return p.find(key) != p.end(); }

// 노드 도착 후 동작. params 는 액션 종류별:
//   STRAIGHT : distance (m, 필수, 0 아님. + 전진 / - 후진), speed (m/s, 선택)
//              노드 theta 방향으로 경로계획 없이 직선 이동한다.
//   DOCK     : entry (FORWARD|BACKWARD, 필수), undock_distance (m > 0, 필수),
//              min_charge (% 0~100, 필수), speed (선택)
//   PARK     : entry, undock_distance (필수), speed (선택)
//   DOCK/PARK 의 노드 position 은 도킹(주차) 완료 자세다. 로봇은 그 앞 undock_distance 지점까지
//   A* 로 간 뒤 직선으로 들어간다. 빠져나올 때도 같은 직선을 되짚는다.
struct Action {
    std::string action_id;
    ActionType action_type = ActionType::WAIT;
    double duration = 0.0;
    std::optional<std::string> payload_id;
    Params params;
    cJSON* to_json() const;
    static Action from_json(cJSON* obj);  // throws ValidationError
};

struct TimeWindow {
    double enter = 0.0, exit = 0.0;
    cJSON* to_json() const;
    static TimeWindow from_json(cJSON* obj);
};

struct Point {
    double x = 0.0, y = 0.0;
    cJSON* to_json() const;
};

struct ObstacleInfo {
    double x = 0.0, y = 0.0, width = 0.0, height = 0.0;
    cJSON* to_json() const;
};

struct NodeProgress {
    std::string node_id;
    int sequence_id = 0;
    bool released = false;
    cJSON* to_json() const;
};

struct ActionProgress {
    std::string action_id;
    ActionStatus status = ActionStatus::WAITING;
    cJSON* to_json() const;
};

struct ErrorInfo {
    std::string error_type;
    ErrorLevel level = ErrorLevel::WARNING;
    std::string description;
    cJSON* to_json() const;
};

struct BatteryInfo {
    double charge = 100.0;
    bool charging = false;
    std::optional<double> estimated_runtime;
    cJSON* to_json() const;
};

// =============================================================================
// Order : FMS -> Robot
// =============================================================================

struct OrderNode {
    std::string node_id;
    int sequence_id = 0;
    bool released = false;
    Pose position;
    std::optional<Action> action;
    std::optional<TimeWindow> reserved_window;
    std::vector<std::string> allowed_zone_ids;
    static OrderNode from_json(cJSON* obj);
};

struct Order {
    std::string version = PROTOCOL_VERSION;
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;

    std::string order_id;
    int order_update_id = 0;
    std::optional<std::string> task_id;
    std::vector<OrderNode> nodes;

    // schemas.py Order._check_sequence 검증까지 포함
    static Order from_json_string(const std::string& payload);
};

// =============================================================================
// State : Robot -> FMS
// =============================================================================

// 싣고 있는 적재물 하나. PICK 이 끝나면 생기고 DROP 이 끝나면 사라진다 (common/schemas.py LoadInfo).
struct LoadInfo {
    std::string tray;        // 싣는 순서로 채운다: T1, T2, ...
    std::string payload_id;
};

struct State {
    std::string version = PROTOCOL_VERSION;
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;
    bool traffic_control = true;

    RobotState state = RobotState::IDLE;
    std::optional<BusySubState> sub_state;
    OperatingMode mode = OperatingMode::AUTO;
    bool paused = false;
    std::optional<PauseSource> pause_source;

    Pose pose;
    double velocity = 0.0;
    double width = 0.5;
    double length = 0.7;

    std::vector<Point> local_path;

    // 현재 주행에 쓰는 맵. FMS 는 이 값이 활성 맵과 같은 로봇에게만 job 을 준다.
    // 둘 다 값이 있거나 둘 다 비어 있어야 한다.
    std::optional<std::string> map_id;
    std::optional<std::string> map_version;

    // 위치를 아는가 + 마지막 스캔 매칭 점수 (0~1). UNLOCALIZED 면 pose 는 믿을 수 없다
    LocalizationState localization = LocalizationState::UNLOCALIZED;
    double localization_score = 0.0;

    std::string last_node_id;
    int last_node_sequence_id = 0;

    std::optional<std::string> order_id;
    int order_update_id = 0;
    std::vector<NodeProgress> node_states;
    std::vector<ActionProgress> action_states;

    BatteryInfo battery;
    std::vector<ErrorInfo> errors;
    std::vector<LoadInfo> loads;      // 지금 싣고 있는 적재물 (FMS 가 장부와 대조한다)
    std::vector<ObstacleInfo> detected_obstacles;

    std::string to_json_string() const;
};

// =============================================================================
// Factsheet : Robot -> FMS  (fms/v1/{id}/factsheet, retained, 접속할 때 한 번)
// =============================================================================
// 바뀌지 않는 로봇 사양. FMS 가 후보 필터(지원 액션)와 점유 존 지원 판정에 쓴다 (common/schemas.py Factsheet).
struct Factsheet {
    std::string version = PROTOCOL_VERSION;
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;
    std::string model = "amr-sim";
    double width = 0.5, length = 0.7;
    double max_speed = 1.0;
    int trays = 2;
    std::vector<ActionType> actions;
    bool traffic_control = true;
    bool reports_loads = true;

    std::string to_json_string() const;
};

// =============================================================================
// Connection : Robot -> FMS
// =============================================================================

struct Connection {
    std::string version = PROTOCOL_VERSION;
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;
    ConnectionState connection_state = ConnectionState::ONLINE;

    std::string to_json_string() const;
};

// =============================================================================
// InstantAction : FMS -> Robot
// =============================================================================

struct InstantAction {
    std::string version = PROTOCOL_VERSION;
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;

    std::string action_id;
    InstantActionType action_type = InstantActionType::PAUSE;
    Params params;

    static InstantAction from_json_string(const std::string& payload);
    std::string to_json_string() const;  // 로봇 클라이언트가 만들 일은 없지만 CLI 툴에서 쓴다

    // params 헬퍼 (param_double 등의 얇은 래퍼)
    double get_double(const std::string& key, double def) const;
    std::string get_string(const std::string& key, const std::string& def) const;
    int get_int(const std::string& key, int def) const;
    bool has(const std::string& key) const;
};

// =============================================================================
// 토픽 헬퍼
// =============================================================================

// =============================================================================
// PhysicsDebug : Robot -> 뷰어 (프로토콜 밖)
// =============================================================================
// FMS 와 맞출 필요가 없는 디버그 전용 토픽이다 (fms/v1/{id}/physics). State 는 extra=forbid 라 필드를
// 더할 수 없어서 따로 뺐다. tick 마다(20 Hz) 발행하고 읽는 쪽은 뷰어뿐이다. 물리 월드의 관측값 전부 + 제어 상태.
struct PhysicsDebug {
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;
    double sim_time = 0.0;
    std::string state, sub_state, action;  // 비어 있으면 없음

    double x = 0, y = 0, theta = 0;                // 실제(참) 자세 = GT
    double odom_x = 0, odom_y = 0, odom_theta = 0;  // 바퀴 엔코더 적분 자세 (보정 전)
    double est_x = 0, est_y = 0, est_theta = 0;     // 로봇이 아는 자세 (보정된 추정 = State.pose)
    // 위치추정(라이다 시뮬레이션) 설정과 통계
    double loc_rate = 0, loc_sigma_xy = 0, loc_sigma_theta = 0, loc_gain = 0, loc_dropout = 0;
    long loc_corrections = 0, loc_dropouts = 0;
    double loc_step_xy = 0, loc_step_theta = 0;
    double v_fwd = 0, v_lat = 0, yaw_rate = 0;
    double wheel_w[2] = {0, 0}, wheel_cmd[2] = {0, 0}, slip[2] = {0, 0};
    double cmd_v = 0, cmd_w = 0;
    double wall_force = 0;
    bool ghost = false, collided = false, at_rest = true, straight = false;

    // 설정
    double friction = 0, mass = 0, wheel_radius = 0, track = 0, max_wheel_torque = 0;
    double max_velocity = 0, max_acceleration = 0;
    // 몸체 크기와 지금 맵. 다른 로봇이 이 토픽을 듣고 이 로봇을 장애물로 인식한다 (로봇 간 인식, comm.cpp)
    double width = 0, length = 0;
    std::string map_id;  // 비어 있으면 맵 uid 없음 (--map 으로 직접 읽은 맵)

    // 경로
    int path_points = 0;
    double path_remaining = 0;  // 지금 자세에서 local_path 를 따라 남은 길이 (m)
    bool has_goal = false;
    double goal_x = 0, goal_y = 0;

    std::string to_json_string() const;
};

// =============================================================================
// NavigationDebug : Robot -> 뷰어 (프로토콜 밖)
// =============================================================================
// Global 경로(지금 향하는 노드 하나까지의 정상 경로, 다음 구간은 도착한 뒤 생긴다)와 Local 계획 상태.
// sim/v1/{id}/navigation, retained. 변경 시(+ 5 s 하트비트)만 발행하고 Order 종료/취소 땐 status=IDLE 과 빈 경로로 비운다.
// 실제로 추종하는 경로는 State.local_path 다 (여기는 예상 경로).
struct NavigationDebug {
    long long header_id = 0;
    double timestamp = 0.0;
    std::string robot_id;
    std::string order_id;             // 비어 있으면 Order 없음
    int version = 0;                  // Global 경로가 바뀔 때마다 증가
    std::string status = "IDLE";      // IDLE(움직이는 구간 없음) | READY(global_path 있음)
    int current_index = 0;            // 지금 향하는 노드 번호
    std::vector<std::pair<double, double>> global_path;
    bool detour_active = false;       // Local 우회/재경로 중
    bool has_local_goal = false;
    double local_goal_x = 0, local_goal_y = 0;  // 우회 경로가 정상 경로에 합류하는 지점
    double plan_radius = 0;           // m, 로컬 계획 반경 (min(--local-plan-radius, --sensor-range))
    double plan_rate = 0;             // Hz

    std::string to_json_string() const;
};

// =============================================================================
// 공유 세계 (시뮬 전용, 프로토콜 밖)
// =============================================================================
// 로봇 프로세스는 서로 독립이라, 모두가 같이 보는 장애물과 서로의 몸체는 MQTT 로 맞춘다 (comm.cpp 가 받고 executor.sync_world 가 반영).
// 월드 장애물: sim/v1/world/obstacles/{id} (retained). 뷰어/도구가 놓는다.
struct WorldObstacle {
    std::string id;
    double x = 0, y = 0, width = 0.4, height = 0.4;  // 중심, 크기 (m)
    std::string map_id;                               // 비어 있으면 맵 구분 없음
};
// 다른 로봇: 그 로봇의 fms/v1/{id}/physics 에서 읽은 참 자세와 몸체 크기.
struct PeerRobot {
    std::string id;
    double x = 0, y = 0, theta = 0;
    double width = 0.5, length = 0.7;
    double v = 0;            // 진행 방향 속도 (physics v_fwd, m/s). 이동 예측(EXT-09)에 쓴다
    std::string map_id;
};

constexpr const char* TOPIC_PREFIX = "fms/v1";

std::string topic_order(const std::string& robot_id);
std::string topic_state(const std::string& robot_id);
std::string topic_connection(const std::string& robot_id);
std::string topic_factsheet(const std::string& robot_id);
std::string topic_instant(const std::string& robot_id);
std::string topic_sim_teleport(const std::string& robot_id);  // sim/v1/{id}/teleport (시뮬 전용, 프로토콜 밖)
std::string topic_physics(const std::string& robot_id);
std::string topic_sim_navigation(const std::string& robot_id);  // sim/v1/{id}/navigation (디버그, retained)
// 월드 장애물 (시뮬 전용, 프로토콜 밖). 장애물 하나당 retained 토픽 하나: JSON {x, y, width, height, map_id?}, 빈 페이로드 = 삭제.
// 모든 로봇과 뷰어가 구독해서 같은 장애물을 본다 (나중에 뜬 로봇도 retained 로 받는다).
std::string topic_sim_world_obstacle(const std::string& obstacle_id);  // sim/v1/world/obstacles/{id}
constexpr const char* TOPIC_SIM_WORLD_OBSTACLES_PREFIX = "sim/v1/world/obstacles/";
constexpr const char* TOPIC_SIM_WORLD_OBSTACLES_ALL = "sim/v1/world/obstacles/+";
constexpr const char* TOPIC_PHYSICS_ALL = "fms/v1/+/physics";

}  // namespace fms
