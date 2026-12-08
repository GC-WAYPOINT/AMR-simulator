#pragma once
// 안전 영역 후진용 기하: 회전한 직사각형(몸체) 겹침 판정. 엔진·MQTT 와 무관해 단위 테스트로 본다.
#include <cmath>

namespace fms {

// 중심 (x, y), 진행 방향 theta, 진행 방향 길이 length, 옆 폭 width 인 직사각형
struct OrientedBox {
    double x = 0, y = 0, theta = 0, length = 0, width = 0;
};

// 분리축 정리(SAT): 두 직사각형의 변 방향 4 축 어디에도 투영이 떨어지지 않으면 겹친다. 맞닿은 경우도 겹침으로 본다.
inline bool boxes_overlap(const OrientedBox& a, const OrientedBox& b) {
    const OrientedBox* boxes[2] = {&a, &b};
    const double dx = b.x - a.x, dy = b.y - a.y;
    for (const OrientedBox* axis_box : boxes) {
        const double c = std::cos(axis_box->theta), s = std::sin(axis_box->theta);
        const double axes[2][2] = {{c, s}, {-s, c}};
        for (auto& ax : axes) {
            auto half = [&](const OrientedBox& o) {
                const double oc = std::cos(o.theta), os = std::sin(o.theta);
                return o.length / 2 * std::abs(oc * ax[0] + os * ax[1]) + o.width / 2 * std::abs(-os * ax[0] + oc * ax[1]);
            };
            if (std::abs(dx * ax[0] + dy * ax[1]) > half(a) + half(b)) return false;
        }
    }
    return true;
}

// 몸체 기준 앞쪽(진행 방향 성분 > 0)에 있는 점인가
inline bool point_ahead(const OrientedBox& body, double px, double py) {
    return (px - body.x) * std::cos(body.theta) + (py - body.y) * std::sin(body.theta) > 0;
}

}  // namespace fms
