// 맵 데이터 모델 (common/map_model.py 포팅)
// 좌표계: world 는 미터, origin 은 이미지 좌상단 픽셀의 world 좌표.
// y 축은 뒤집지 않는다 (world y 도 아래로 증가) — 벤더 맵 포맷에 맞춘 것.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fms {

struct OccupancyZone {
    std::string id;
    double cx, cy, ux, uy, half_width, half_height;
};

// 감속 구역 (annotations.json 의 type=slow). 구역 안에서는 speed_limit(m/s) 이하로 달린다. 주행을 막지는 않는다.
struct SlowZone {
    std::string id;
    std::vector<std::pair<double, double>> polygon;
    double speed_limit;
};

// 작업 전용 구역 (annotations.json 의 type=work). 구간의 출발점이나 목적지가 구역 안일 때만 경로가 들어간다.
// 정적 grid 에는 굽지 않고 계획 때 막는다. 직선 액션(STRAIGHT/DOCK)에는 적용하지 않는다.
struct WorkZone {
    std::string id;
    std::vector<std::pair<double, double>> polygon;
};

// 값 자체가 python classify_grid() 의 코드값과 같다: 0=OCCUPIED, 1=UNKNOWN, 2=FREE
enum class CellType { OCCUPIED = 0, UNKNOWN = 1, FREE = 2 };
inline bool drivable(CellType c) { return c == CellType::FREE; }

struct MapMetadata {
    std::string name = "map";
    std::string image;
    double resolution = 0.05;
    double origin_x = 0.0, origin_y = 0.0;
    int width_px = 0, height_px = 0;
    int occupied_thresh = 64;
    int free_thresh = 192;

    static MapMetadata load(const std::string& json_path);  // throws std::runtime_error
    double width_m() const { return width_px * resolution; }
    double height_m() const { return height_px * resolution; }
};

class MapModel {
public:
    MapMetadata metadata;
    std::string base_dir;
    std::vector<OccupancyZone> occupancy_zones;
    std::vector<SlowZone> slow_zones;
    std::vector<WorkZone> work_zones;
    // (x, y) 에서 허용되는 최고 속도. 감속 구역 밖이면 +inf, 여러 구역이 겹치면 가장 낮은 값.
    double speed_limit_at(double x, double y) const;
    bool traffic_blocked(double x, double y, double margin,
                         const std::vector<std::string>& allowed = {}) const;

    // (x, y) 가 allowed 에 없는 작업 전용 구역(+margin) 에 걸리는가
    bool work_blocked(double x, double y, double margin, const std::vector<std::string>& allowed = {}) const;
    // 이 구간에서 열어 줄 작업 전용 구역 ID: 출발점이나 목적지 중 하나라도 구역 안이면 연다.
    // 목적지는 구역 + 로봇 반폭까지 "안" 으로 본다 (그 띠 안의 목적지는 열지 않으면 갈 수 없다).
    // 출발점은 그보다 10 cm 안쪽부터만 "안" 이다 (구역 가장자리를 스치며 달리다 다시 계획할 때 추종/추정 오차로 열리지 않게).
    std::vector<std::string> open_work_zones(std::pair<double, double> start,
                                             const std::vector<std::pair<double, double>>& goals,
                                             double robot_width) const;
    // 계획용 grid 의 창(왼쪽 위 픽셀 x0,y0, 크기 w*h)에서 allowed 에 없는 점유/작업 전용 구역 칸을 0 으로 만든다.
    // 점유 존 여유는 외접원 + 0.1 m, 작업 전용 구역 여유는 반폭이다.
    void block_zones(std::vector<uint8_t>& grid, int x0, int y0, int w, int h, double robot_width, double robot_length,
                     const std::vector<std::string>& allowed) const;
    // 한 점에 대한 block_zones 판정 (직선 시야/곡선 샘플 검사용)
    bool zone_blocked(double x, double y, double robot_width, double robot_length,
                      const std::vector<std::string>& allowed) const;

    static MapModel load(const std::string& metadata_path);

    std::pair<int, int> world_to_pixel(double x, double y) const;
    std::pair<double, double> pixel_to_world(int px, int py) const;
    bool in_bounds(double x, double y) const;

    CellType cell_at(double x, double y) const;
    bool is_free(double x, double y) const;

    // 0=OCCUPIED, 1=UNKNOWN, 2=FREE. shape: height_px*width_px, index = py*width_px+px
    const std::vector<uint8_t>& classify_grid() const;

private:
    mutable std::vector<uint8_t> grey_;       // lazy: 원본 그레이스케일
    mutable std::vector<uint8_t> classified_;  // lazy: 0/1/2 분류
    mutable bool grid_loaded_ = false;

    void ensure_loaded() const;
    CellType classify_grey(int grey) const;
};

}  // namespace fms
