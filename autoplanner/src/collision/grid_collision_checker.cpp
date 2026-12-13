#include "autoplanner/collision/grid_collision_checker.h"

#include <cmath>

namespace autoplanner {

GridCollisionChecker::GridCollisionChecker(const GridMap& map)
    : map_(map) {}

bool GridCollisionChecker::isStateValid(const Point2d& p) const {
    if (!(p.x >= 0 && p.x < map_.width() && p.y >= 0 && p.y < map_.height())) {
        return false;
    }
    return map_.isFree(static_cast<int>(p.x), static_cast<int>(p.y));
}

bool GridCollisionChecker::isSegmentValid(const Point2d& a, const Point2d& b) const {
    if (!isStateValid(a) || !isStateValid(b)) return false;
    int x = static_cast<int>(a.x), y = static_cast<int>(a.y);
    const int end_x = static_cast<int>(b.x), end_y = static_cast<int>(b.y);
    const int sx = b.x > a.x ? 1 : -1;
    const int sy = b.y > a.y ? 1 : -1;
    const double dx = std::abs(b.x - a.x), dy = std::abs(b.y - a.y);

    // Visit each crossed cell. Fixed sampling can miss a short intersection
    // near a corner even when the whole control step is shorter than one cell.
    while (x != end_x || y != end_y) {
        const double tx = std::abs(x + (sx > 0) - a.x) * dy;
        const double ty = std::abs(y + (sy > 0) - a.y) * dx;
        const bool cross_x = x != end_x && (y == end_y || tx <= ty);
        const bool cross_y = y != end_y && (x == end_x || ty <= tx);
        // At a simultaneous crossing floor() assigns the exact corner to
        // the cell on the positive side of each axis.
        if (cross_x && cross_y && sx != sy &&
            !map_.isFree(x + (sx > 0), y + (sy > 0))) return false;
        if (cross_x) x += sx;
        if (cross_y) y += sy;
        if (!map_.isFree(x, y)) return false;
    }
    return true;
}

bool GridCollisionChecker::isPoseSegmentValid(const Pose2d& a, const Pose2d& b) const {
    return isSegmentValid({a.x, a.y}, {b.x, b.y});
}

bool GridCollisionChecker::isPathValid(const std::vector<Point2d>& path) const {
    if (path.empty()) return true;
    if (!isStateValid(path.front())) return false;
    for (std::size_t i = 1; i < path.size(); ++i) {
        if (!isSegmentValid(path[i - 1], path[i])) return false;
    }
    return true;
}

}  // namespace autoplanner
