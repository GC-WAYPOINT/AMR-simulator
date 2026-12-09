#include <limits>
#include "map_model.hpp"

#include <cjson/cJSON.h>

#include <cmath>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include "../third_party/stb_image.h"

namespace fms {

static std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open file: " + path);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static std::string dirname_of(const std::string& path) {
    const auto parent = std::filesystem::path(path).parent_path();
    return parent.empty() ? "." : parent.string();
}

MapMetadata MapMetadata::load(const std::string& json_path) {
    std::string text = read_file(json_path);
    cJSON* root = cJSON_Parse(text.c_str());
    if (!root) throw std::runtime_error("failed to parse map metadata JSON: " + json_path);

    MapMetadata m;
    auto get_str = [&](const char* k, const std::string& def) -> std::string {
        cJSON* f = cJSON_GetObjectItemCaseSensitive(root, k);
        return (f && cJSON_IsString(f)) ? f->valuestring : def;
    };
    auto get_num = [&](const char* k, double def) -> double {
        cJSON* f = cJSON_GetObjectItemCaseSensitive(root, k);
        return (f && cJSON_IsNumber(f)) ? f->valuedouble : def;
    };
    m.name = get_str("name", "map");
    cJSON* img = cJSON_GetObjectItemCaseSensitive(root, "image");
    if (!img || !cJSON_IsString(img)) { cJSON_Delete(root); throw std::runtime_error("image field is required"); }
    m.image = img->valuestring;
    cJSON* res = cJSON_GetObjectItemCaseSensitive(root, "resolution");
    if (!res || !cJSON_IsNumber(res) || res->valuedouble <= 0) {
        cJSON_Delete(root);
        throw std::runtime_error("resolution must be a positive number");
    }
    m.resolution = res->valuedouble;
    m.origin_x = get_num("origin_x", 0.0);
    m.origin_y = get_num("origin_y", 0.0);
    cJSON* wp = cJSON_GetObjectItemCaseSensitive(root, "width_px");
    cJSON* hp = cJSON_GetObjectItemCaseSensitive(root, "height_px");
    if (!wp || !hp) { cJSON_Delete(root); throw std::runtime_error("width_px/height_px required"); }
    m.width_px = (int)wp->valuedouble;
    m.height_px = (int)hp->valuedouble;
    m.occupied_thresh = (int)get_num("occupied_thresh", 64);
    m.free_thresh = (int)get_num("free_thresh", 192);
    cJSON_Delete(root);

    if (m.occupied_thresh >= m.free_thresh)
        throw std::runtime_error("occupied_thresh must be less than free_thresh");
    return m;
}

MapModel MapModel::load(const std::string& metadata_path) {
    MapModel model;
    model.metadata = MapMetadata::load(metadata_path);
    model.base_dir = dirname_of(metadata_path);
    const auto annotations = model.base_dir + "/annotations.json";
    if (std::filesystem::exists(annotations)) {
        const auto text = read_file(annotations);
        cJSON* root = cJSON_Parse(text.c_str());
        if (!root) throw std::runtime_error("invalid annotations.json");
        struct Guard { cJSON* p; ~Guard() { cJSON_Delete(p); } } guard{root};
        cJSON* zones = cJSON_GetObjectItemCaseSensitive(root, "zones");
        cJSON* z;
        cJSON_ArrayForEach(z, zones) {
            cJSON* type = cJSON_GetObjectItemCaseSensitive(z, "type");
            if (cJSON_IsString(type) && std::string(type->valuestring) == "slow") {
                // 감속 구역: 임의 다각형 + speed_limit. 값이 잘못됐으면 맵을 거부하지 않고 그 구역만 건너뛴다.
                cJSON* sid = cJSON_GetObjectItemCaseSensitive(z, "zone_id");
                cJSON* limit = cJSON_GetObjectItemCaseSensitive(z, "speed_limit");
                cJSON* spoly = cJSON_GetObjectItemCaseSensitive(z, "polygon");
                if (!cJSON_IsNumber(limit) || !(limit->valuedouble > 0) || !cJSON_IsArray(spoly)) continue;
                SlowZone slow{cJSON_IsString(sid) ? sid->valuestring : "", {}, limit->valuedouble};
                cJSON* sp;
                bool ok = true;
                cJSON_ArrayForEach(sp, spoly) {
                    cJSON* x = cJSON_GetObjectItemCaseSensitive(sp, "x");
                    cJSON* y = cJSON_GetObjectItemCaseSensitive(sp, "y");
                    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y)) { ok = false; break; }
                    slow.polygon.emplace_back(x->valuedouble, y->valuedouble);
                }
                if (ok && slow.polygon.size() >= 3) model.slow_zones.push_back(std::move(slow));
                continue;
            }
            if (cJSON_IsString(type) && std::string(type->valuestring) == "work") {
                // 통행 제한이라 값이 잘못되면 조용히 무시하지 않고 맵을 거부한다 (점유 존과 같다)
                cJSON* wid = cJSON_GetObjectItemCaseSensitive(z, "zone_id");
                cJSON* wpoly = cJSON_GetObjectItemCaseSensitive(z, "polygon");
                if (!cJSON_IsString(wid) || !cJSON_IsArray(wpoly) || cJSON_GetArraySize(wpoly) < 3)
                    throw std::runtime_error("invalid work zone");
                WorkZone work{wid->valuestring, {}};
                cJSON* wp;
                cJSON_ArrayForEach(wp, wpoly) {
                    cJSON* x = cJSON_GetObjectItemCaseSensitive(wp, "x");
                    cJSON* y = cJSON_GetObjectItemCaseSensitive(wp, "y");
                    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble))
                        throw std::runtime_error("invalid work zone polygon");
                    work.polygon.emplace_back(x->valuedouble, y->valuedouble);
                }
                model.work_zones.push_back(std::move(work));
                continue;
            }
            if (!cJSON_IsString(type) || std::string(type->valuestring) != "occupancy") continue;
            cJSON* id = cJSON_GetObjectItemCaseSensitive(z, "zone_id");
            cJSON* poly = cJSON_GetObjectItemCaseSensitive(z, "polygon");
            if (!cJSON_IsString(id) || !cJSON_IsArray(poly)
                    || (cJSON_GetArraySize(poly) != 4 && cJSON_GetArraySize(poly) != 5))
                throw std::runtime_error("invalid occupancy zone");
            std::vector<std::pair<double,double>> points;
            cJSON* p;
            cJSON_ArrayForEach(p, poly) {
                cJSON* x = cJSON_GetObjectItemCaseSensitive(p, "x");
                cJSON* y = cJSON_GetObjectItemCaseSensitive(p, "y");
                if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y) || !std::isfinite(x->valuedouble) || !std::isfinite(y->valuedouble))
                    throw std::runtime_error("invalid occupancy polygon");
                points.emplace_back(x->valuedouble,y->valuedouble);
            }
            if (points.size() == 5) {
                if (std::hypot(points[0].first-points[4].first,points[0].second-points[4].second) >= 1e-8)
                    throw std::runtime_error("invalid closed occupancy rectangle");
                points.pop_back();
            }
            const auto [ax,ay] = points[0]; const auto [bx,by] = points[1];
            const auto [cx,cy] = points[2]; const auto [dx,dy] = points[3];
            const double ex=bx-ax, ey=by-ay, fx=dx-ax, fy=dy-ay;
            const double width=std::hypot(ex,ey), height=std::hypot(fx,fy);
            if (std::min(width,height) <= 1e-9 || std::abs(ex*fx+ey*fy) > 1e-6*width*height
                    || std::hypot(cx-(bx+dx-ax),cy-(by+dy-ay)) > 1e-6*std::max(width,height))
                throw std::runtime_error("occupancy zone must be a rectangle");
            model.occupancy_zones.push_back({id->valuestring,(ax+cx)/2,(ay+cy)/2,ex/width,ey/width,width/2,height/2});
        }
    }
    return model;
}

namespace {

// ray casting (common/map_annotations.py Zone.contains 와 같은 규칙)
bool polygon_contains(const std::vector<std::pair<double, double>>& polygon, double x, double y) {
    bool inside = false;
    const size_t n = polygon.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const auto& [xi, yi] = polygon[i];
        const auto& [xj, yj] = polygon[j];
        if (((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) inside = !inside;
    }
    return inside;
}

// 점이 다각형 안이거나 변에서 margin 이내인가
bool polygon_near(const std::vector<std::pair<double, double>>& polygon, double x, double y, double margin) {
    if (polygon_contains(polygon, x, y)) return true;
    const size_t n = polygon.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const auto& [ax, ay] = polygon[j];
        const auto& [bx, by] = polygon[i];
        const double vx = bx - ax, vy = by - ay, len2 = vx * vx + vy * vy;
        const double t = len2 > 0 ? std::clamp(((x - ax) * vx + (y - ay) * vy) / len2, 0.0, 1.0) : 0.0;
        if (std::hypot(x - ax - t * vx, y - ay - t * vy) <= margin) return true;
    }
    return false;
}

bool listed(const std::vector<std::string>& ids, const std::string& id) {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
}

double occupancy_margin(double robot_width, double robot_length) {
    return std::hypot(robot_width, robot_length) / 2 + 0.1;
}

}  // namespace

bool MapModel::work_blocked(double x, double y, double margin, const std::vector<std::string>& allowed) const {
    for (const auto& z : work_zones)
        if (!listed(allowed, z.id) && polygon_near(z.polygon, x, y, margin)) return true;
    return false;
}

std::vector<std::string> MapModel::open_work_zones(std::pair<double, double> start,
                                                   const std::vector<std::pair<double, double>>& goals,
                                                   double robot_width) const {
    const double goal_margin = robot_width / 2;
    const double start_margin = std::max(0.0, goal_margin - 0.1);
    std::vector<std::string> open;
    for (const auto& z : work_zones) {
        bool inside = polygon_near(z.polygon, start.first, start.second, start_margin);
        for (const auto& g : goals) inside = inside || polygon_near(z.polygon, g.first, g.second, goal_margin);
        if (inside) open.push_back(z.id);
    }
    return open;
}

bool MapModel::zone_blocked(double x, double y, double robot_width, double robot_length,
                            const std::vector<std::string>& allowed) const {
    return traffic_blocked(x, y, occupancy_margin(robot_width, robot_length), allowed)
           || work_blocked(x, y, robot_width / 2, allowed);
}

void MapModel::block_zones(std::vector<uint8_t>& grid, int x0, int y0, int w, int h, double robot_width,
                           double robot_length, const std::vector<std::string>& allowed) const {
    // 구역의 경계 상자 안 칸만 본다 (큰 맵에서 전체를 훑지 않게)
    auto each_cell = [&](double min_x, double min_y, double max_x, double max_y, auto&& blocked) {
        const auto a = world_to_pixel(min_x, min_y), b = world_to_pixel(max_x, max_y);
        for (int py = std::max(y0, a.second - 1); py <= std::min(y0 + h - 1, b.second + 1); ++py)
            for (int px = std::max(x0, a.first - 1); px <= std::min(x0 + w - 1, b.first + 1); ++px) {
                const auto p = pixel_to_world(px, py);
                if (blocked(p.first, p.second)) grid[(size_t)(py - y0) * w + (px - x0)] = 0;
            }
    };
    const double om = occupancy_margin(robot_width, robot_length);
    for (const auto& z : occupancy_zones) {
        if (listed(allowed, z.id)) continue;
        const double hw = z.half_width + om, hh = z.half_height + om;
        const double ex = std::abs(z.ux) * hw + std::abs(z.uy) * hh, ey = std::abs(z.uy) * hw + std::abs(z.ux) * hh;
        each_cell(z.cx - ex, z.cy - ey, z.cx + ex, z.cy + ey, [&](double x, double y) {
            const double dx = x - z.cx, dy = y - z.cy;
            return std::abs(z.ux * dx + z.uy * dy) <= hw && std::abs(-z.uy * dx + z.ux * dy) <= hh;
        });
    }
    const double wm = robot_width / 2;
    for (const auto& z : work_zones) {
        if (listed(allowed, z.id)) continue;
        double min_x = z.polygon[0].first, max_x = min_x, min_y = z.polygon[0].second, max_y = min_y;
        for (const auto& [px, py] : z.polygon) {
            min_x = std::min(min_x, px); max_x = std::max(max_x, px);
            min_y = std::min(min_y, py); max_y = std::max(max_y, py);
        }
        each_cell(min_x - wm, min_y - wm, max_x + wm, max_y + wm,
                  [&](double x, double y) { return polygon_near(z.polygon, x, y, wm); });
    }
}

double MapModel::speed_limit_at(double x, double y) const {
    double limit = std::numeric_limits<double>::infinity();
    for (const auto& z : slow_zones) {
        if (polygon_contains(z.polygon, x, y)) limit = std::min(limit, z.speed_limit);
    }
    return limit;
}

bool MapModel::traffic_blocked(double x, double y, double margin, const std::vector<std::string>& allowed) const {
    for (const auto& z : occupancy_zones) {
        if (std::find(allowed.begin(), allowed.end(), z.id) != allowed.end()) continue;
        const double dx=x-z.cx, dy=y-z.cy;
        if (std::abs(z.ux*dx+z.uy*dy) <= z.half_width+margin
                && std::abs(-z.uy*dx+z.ux*dy) <= z.half_height+margin) return true;
    }
    return false;
}

std::pair<int, int> MapModel::world_to_pixel(double x, double y) const {
    const auto& m = metadata;
    int px = (int)std::floor((x - m.origin_x) / m.resolution);
    int py = (int)std::floor((y - m.origin_y) / m.resolution);
    return {px, py};
}

std::pair<double, double> MapModel::pixel_to_world(int px, int py) const {
    const auto& m = metadata;
    double x = m.origin_x + (px + 0.5) * m.resolution;
    double y = m.origin_y + (py + 0.5) * m.resolution;
    return {x, y};
}

bool MapModel::in_bounds(double x, double y) const {
    auto [px, py] = world_to_pixel(x, y);
    return px >= 0 && px < metadata.width_px && py >= 0 && py < metadata.height_px;
}

void MapModel::ensure_loaded() const {
    if (grid_loaded_) return;
    std::string path = base_dir + "/" + metadata.image;
    int w, h, channels;
    unsigned char* data = stbi_load(path.c_str(), &w, &h, &channels, 1);  // force grey
    if (!data) throw std::runtime_error("cannot read image: " + path);
    if (w != metadata.width_px || h != metadata.height_px) {
        stbi_image_free(data);
        throw std::runtime_error("image size does not match metadata");
    }
    grey_.assign(data, data + (size_t)w * h);
    stbi_image_free(data);

    classified_.resize(grey_.size());
    for (size_t i = 0; i < grey_.size(); ++i) {
        classified_[i] = (uint8_t)classify_grey(grey_[i]);
    }
    grid_loaded_ = true;
}

CellType MapModel::classify_grey(int grey) const {
    if (grey >= metadata.free_thresh) return CellType::FREE;
    if (grey <= metadata.occupied_thresh) return CellType::OCCUPIED;
    return CellType::UNKNOWN;
}

CellType MapModel::cell_at(double x, double y) const {
    if (!in_bounds(x, y)) return CellType::OCCUPIED;
    ensure_loaded();
    auto [px, py] = world_to_pixel(x, y);
    return static_cast<CellType>(classified_[(size_t)py * metadata.width_px + px]);
}

bool MapModel::is_free(double x, double y) const { return drivable(cell_at(x, y)); }

const std::vector<uint8_t>& MapModel::classify_grid() const {
    ensure_loaded();
    // classified_ 는 이미 0=OCCUPIED,1=UNKNOWN,2=FREE 코드값이다 (CellType enum 순서와 일치)
    return classified_;
}

}  // namespace fms
