#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace lumina
{
struct RasterGeometry
{
  int width, height;
  double resolution, x, y;
};

inline double swept_footprint_cost(
  const unsigned char * cells, RasterGeometry geometry, double radius,
  double start_x, double start_y, double end_x, double end_y)
{
  start_x = (start_x - geometry.x) / geometry.resolution;
  end_x = (end_x - geometry.x) / geometry.resolution;
  start_y = (start_y - geometry.y) / geometry.resolution;
  end_y = (end_y - geometry.y) / geometry.resolution;
  const double reach = radius / geometry.resolution;
  const double reach_squared = reach * reach;
  const double left = std::min(start_x, end_x) - reach;
  const double right = std::max(start_x, end_x) + reach;
  const double bottom = std::min(start_y, end_y) - reach;
  const double top = std::max(start_y, end_y) + reach;
  if (left < 0 || bottom < 0 || right >= geometry.width || top >= geometry.height) {
    return -1.0;
  }
  const double dx = end_x - start_x, dy = end_y - start_y;
  const double length_squared = dx * dx + dy * dy;
  const auto square_distance = [](double x, double y, int col, int row) {
    const double u = x - std::clamp(x, static_cast<double>(col), col + 1.0);
    const double v = y - std::clamp(y, static_cast<double>(row), row + 1.0);
    return u * u + v * v;
  };
  double peak = 0.0;
  for (int row = std::max(0, static_cast<int>(std::ceil(bottom)) - 1); row <= top; ++row) {
    for (int col = std::max(0, static_cast<int>(std::ceil(left)) - 1); col <= right; ++col) {
      const auto cost = cells[row * geometry.width + col];
      if (!cost) {
        continue;
      }
      double distance = std::min(square_distance(start_x, start_y, col, row),
        square_distance(end_x, end_y, col, row));
      if (length_squared > 0.0 && distance > 0.0) {
        double enter = 0.0, leave = 1.0;
        const auto restrict_interval = [&](double start, double delta, int edge) {
          if (delta == 0.0) {
            return start >= edge && start <= edge + 1.0;
          }
          const double a = (edge - start) / delta, b = (edge + 1.0 - start) / delta;
          enter = std::max(enter, std::min(a, b));
          leave = std::min(leave, std::max(a, b));
          return enter <= leave;
        };
        if (restrict_interval(start_x, dx, col) && restrict_interval(start_y, dy, row)) {
          distance = 0.0;
        } else {
          // When the segment misses the square, its nearest feature is an
          // endpoint or a square corner.
          for (int y = row; y <= row + 1; ++y) {
            for (int x = col; x <= col + 1; ++x) {
              const double u = x - start_x, v = y - start_y;
              const double t = std::clamp((u * dx + v * dy) / length_squared, 0.0, 1.0);
              const double fx = u - t * dx, fy = v - t * dy;
              distance = std::min(distance, fx * fx + fy * fy);
            }
          }
        }
      }
      if (distance <= reach_squared + 1e-10) {
        if (cost >= 254) {
          return -1.0;
        }
        peak = std::max(peak, (cost / 253.0) * std::max(0.0, 1.0 - std::sqrt(distance) / reach));
      }
    }
  }
  return peak;
}

// Soft cost for losing clearance that the reference path already provides.
// Compare at the closest point on the route so a centered passage through a
// narrow opening does not itself cost more than waiting outside the opening.
class ClearancePreference
{
public:
  using Point = std::pair<double, double>;

  void reset(
    const unsigned char * cells, RasterGeometry geometry, double radius,
    std::vector<Point> reference)
  {
    cells_ = cells;
    geometry_ = geometry;
    reach_ = radius / geometry.resolution;
    reference_ = std::move(reference);
    for (auto & p : reference_) {
      p = {(p.first - geometry.x) / geometry.resolution,
        (p.second - geometry.y) / geometry.resolution};
    }
    risk_.assign(geometry.width * geometry.height, -1.);
    excess_.assign(risk_.size(), -1.);
  }

  double cost(double x, double y)
  {
    if (reference_.size() < 2 || reach_ <= 0.) {
      return 0.;
    }
    return interpolate(
      (x - geometry_.x) / geometry_.resolution, (y - geometry_.y) / geometry_.resolution,
      [this](int col, int row) {return excess(col, row);});
  }

private:
  template<typename Sample>
  double interpolate(double x, double y, Sample sample)
  {
    // The stored samples are at cell centers.
    x -= .5;
    y -= .5;
    const int col = static_cast<int>(std::floor(x));
    const int row = static_cast<int>(std::floor(y));
    const double dx = x - col, dy = y - row;
    return (1. - dy) * ((1. - dx) * sample(col, row) + dx * sample(col + 1, row)) +
           dy * ((1. - dx) * sample(col, row + 1) + dx * sample(col + 1, row + 1));
  }

  bool inside(int col, int row) const
  {
    return col >= 0 && col < geometry_.width && row >= 0 && row < geometry_.height;
  }

  double risk(int col, int row)
  {
    if (!inside(col, row)) {
      return 0.;
    }
    double & cached = risk_[row * geometry_.width + col];
    if (cached >= 0.) {
      return cached;
    }
    // The global planner already prefers clearance up to twice the footprint
    // radius. Use the same reach for this preference and retain the hard radius.
    const double comfort = 2. * reach_;
    const int halo = static_cast<int>(std::ceil(comfort));
    double distance = comfort * comfort;
    for (int r = std::max(0, row - halo); r <= std::min(row + halo, geometry_.height - 1); ++r) {
      const double dy = std::max(0., std::abs(r - row) - .5);
      for (int c = std::max(0, col - halo); c <= std::min(col + halo, geometry_.width - 1); ++c) {
        if (cells_[r * geometry_.width + c] >= 254) {
          const double dx = std::max(0., std::abs(c - col) - .5);
          distance = std::min(distance, dx * dx + dy * dy);
        }
      }
    }
    cached = std::min(1., (comfort - std::sqrt(distance)) / reach_);
    return cached;
  }

  double excess(int col, int row)
  {
    if (!inside(col, row)) {
      return 0.;
    }
    double & cached = excess_[row * geometry_.width + col];
    if (cached >= 0.) {
      return cached;
    }
    const double actual = risk(col, row);
    cached = 0.;
    if (actual == 0.) {
      return cached;
    }
    const double x = col + .5, y = row + .5;
    Point closest = reference_.front();
    auto distance_squared = [x, y](Point p) {
        const double dx = x - p.first, dy = y - p.second;
        return dx * dx + dy * dy;
      };
    double best = distance_squared(closest);
    for (std::size_t i = 1; i < reference_.size(); ++i) {
      const auto [ax, ay] = reference_[i - 1];
      const double vx = reference_[i].first - ax, vy = reference_[i].second - ay;
      const double length_squared = vx * vx + vy * vy;
      if (length_squared == 0.) {
        continue;
      }
      const double t = std::clamp(((x - ax) * vx + (y - ay) * vy) / length_squared, 0., 1.);
      const Point point{ax + t * vx, ay + t * vy};
      const double distance = distance_squared(point);
      if (distance < best) {
        best = distance;
        closest = point;
      }
    }
    const double baseline = interpolate(
      closest.first, closest.second, [this](int c, int r) {return risk(c, r);});
    cached = std::max(0., actual - baseline);
    return cached;
  }

  RasterGeometry geometry_{};
  const unsigned char * cells_{nullptr};
  double reach_{0.};
  std::vector<Point> reference_;
  std::vector<double> risk_, excess_;
};

inline constexpr std::int8_t static_clear_marker = 1;
inline constexpr std::int8_t clear_and_margin_marker = 98;
inline constexpr std::int8_t keepout_margin_marker = 99;

inline bool clears_static(std::int8_t marker)
{
  return marker == static_clear_marker || marker == clear_and_margin_marker;
}

inline bool static_costs_match(
  const unsigned char * costs, const std::int8_t * base, std::size_t size, bool track_unknown)
{
  for (std::size_t i = 0; i < size; ++i) {
    unsigned char expected;
    switch (base[i]) {
      case 0: expected = 0; break;
      case 100: expected = 254; break;
      case -1: expected = track_unknown ? 255 : 0; break;
      default: return false;
    }
    if (costs[i] != expected) {
      return false;
    }
  }
  return true;
}

inline void apply_static_clear(
  unsigned char * costs, RasterGeometry geometry, const std::int8_t * mask,
  int min_x, int min_y, int max_x, int max_y)
{
  for (int y = std::max(min_y, 0); y < std::min(max_y, geometry.height); ++y) {
    for (int x = std::max(min_x, 0); x < std::min(max_x, geometry.width); ++x) {
      const int index = y * geometry.width + x;
      if (clears_static(mask[index]) && costs[index] == 254) {
        costs[index] = 0;
      }
    }
  }
}

inline void apply_keepout_mask(
  unsigned char * costs, RasterGeometry target, const std::int8_t * mask, RasterGeometry source,
  int min_x, int min_y, int max_x, int max_y, unsigned char lethal, unsigned char inscribed)
{
  const double ratio = target.resolution / source.resolution;
  const double x_offset = (target.x - source.x) / source.resolution + 0.5 * ratio;
  const double y_offset = (target.y - source.y) / source.resolution + 0.5 * ratio;
  min_x = std::max({min_x, 0, static_cast<int>(std::ceil(-x_offset / ratio))});
  min_y = std::max({min_y, 0, static_cast<int>(std::ceil(-y_offset / ratio))});
  max_x = std::min({max_x, target.width, static_cast<int>(std::ceil((source.width - x_offset) / ratio))});
  max_y = std::min({max_y, target.height, static_cast<int>(std::ceil((source.height - y_offset) / ratio))});
  for (int y = min_y; y < max_y; ++y) {
    const auto row = static_cast<int>(std::floor(y_offset + y * ratio));
    if (row < 0 || row >= source.height) {
      continue;
    }
    for (int x = min_x; x < max_x; ++x) {
      const auto column = static_cast<int>(std::floor(x_offset + x * ratio));
      if (column >= 0 && column < source.width) {
        const auto marker = mask[row * source.width + column];
        auto & cost = costs[y * target.width + x];
        if (marker == 100) {
          cost = lethal;
        } else if (marker == keepout_margin_marker || marker == clear_and_margin_marker) {
          cost = std::max(cost, inscribed);
        }
      }
    }
  }
}
}  // namespace lumina
