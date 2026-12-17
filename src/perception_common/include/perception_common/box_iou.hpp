#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace perception_common
{
namespace detail
{
struct Vec2
{
  double x{0.0};
  double y{0.0};
};

inline double cross2(double ax, double ay, double bx, double by)
{
  return ax * by - ay * bx;
}

inline std::vector<Vec2> orientedBoxCorners(double x, double y, double w, double l, double yaw)
{
  const double hx = 0.5 * std::max(w, 0.0);
  const double hy = 0.5 * std::max(l, 0.0);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  // 逆时针顺序: (-hx,-hy) -> (hx,-hy) -> (hx,hy) -> (-hx,hy)
  const double lx[4] = {-hx, hx, hx, -hx};
  const double ly[4] = {-hy, -hy, hy, hy};
  std::vector<Vec2> corners;
  corners.reserve(4);
  for (int i = 0; i < 4; ++i) {
    corners.push_back(Vec2{
      x + lx[i] * c - ly[i] * s,
      y + lx[i] * s + ly[i] * c});
  }
  return corners;
}

inline double polygonArea(const std::vector<Vec2> & poly)
{
  if (poly.size() < 3) return 0.0;
  double area = 0.0;
  for (size_t i = 0; i < poly.size(); ++i) {
    const auto & p = poly[i];
    const auto & q = poly[(i + 1) % poly.size()];
    area += p.x * q.y - p.y * q.x;
  }
  return 0.5 * std::fabs(area);
}

// Sutherland-Hodgman：用凸多边形 clip 裁剪 subject，二者均需为逆时针顺序
inline std::vector<Vec2> clipPolygonByConvex(
  const std::vector<Vec2> & subject, const std::vector<Vec2> & clip)
{
  std::vector<Vec2> output = subject;
  for (size_t i = 0; i < clip.size() && !output.empty(); ++i) {
    const Vec2 & a = clip[i];
    const Vec2 & b = clip[(i + 1) % clip.size()];
    const double ex = b.x - a.x;
    const double ey = b.y - a.y;
    const auto inside = [&](const Vec2 & p) {
      return cross2(ex, ey, p.x - a.x, p.y - a.y) >= -1e-9;
    };

    const std::vector<Vec2> input = output;
    output.clear();
    output.reserve(input.size() + 2);
    for (size_t j = 0; j < input.size(); ++j) {
      const Vec2 & p = input[j];
      const Vec2 & q = input[(j + 1) % input.size()];
      const bool p_in = inside(p);
      const bool q_in = inside(q);
      if (p_in && q_in) {
        output.push_back(q);
      } else if (p_in && !q_in) {
        const double dx = q.x - p.x;
        const double dy = q.y - p.y;
        const double denom = cross2(dx, dy, ex, ey);
        if (std::fabs(denom) > 1e-12) {
          const double t = cross2(a.x - p.x, a.y - p.y, ex, ey) / denom;
          output.push_back(Vec2{p.x + t * dx, p.y + t * dy});
        }
      } else if (!p_in && q_in) {
        const double dx = q.x - p.x;
        const double dy = q.y - p.y;
        const double denom = cross2(dx, dy, ex, ey);
        if (std::fabs(denom) > 1e-12) {
          const double t = cross2(a.x - p.x, a.y - p.y, ex, ey) / denom;
          output.push_back(Vec2{p.x + t * dx, p.y + t * dy});
        }
        output.push_back(q);
      }
    }
  }
  return output;
}
}  // namespace detail

/// 两个水平放置的旋转矩形（box_msg/Box 的 xy 平面投影）的 BEV IoU。
/// 参数语义与 box_msg/Box 一致：x/y 中心、w 主轴跨度、l 次轴跨度、yaw 绕 z 朝向。
inline double orientedBoxIoU(
  double x1, double y1, double w1, double l1, double yaw1,
  double x2, double y2, double w2, double l2, double yaw2)
{
  const auto p1 = detail::orientedBoxCorners(x1, y1, w1, l1, yaw1);
  const auto p2 = detail::orientedBoxCorners(x2, y2, w2, l2, yaw2);
  const double area1 = detail::polygonArea(p1);
  const double area2 = detail::polygonArea(p2);
  if (area1 <= 1e-12 || area2 <= 1e-12) return 0.0;

  const auto inter_poly = detail::clipPolygonByConvex(p1, p2);
  const double inter_area = detail::polygonArea(inter_poly);
  const double union_area = area1 + area2 - inter_area;
  if (union_area <= 1e-12) return 0.0;
  return std::clamp(inter_area / union_area, 0.0, 1.0);
}

}  // namespace perception_common
