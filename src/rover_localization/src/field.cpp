#include "rover_localization/field.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rover_localization
{

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw)};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {-c * a.x - s * a.y, s * a.x - c * a.y, wrap(-a.yaw)};
}

Point2 transform(const Pose2 & p, const Point2 & q)
{
  const double c = std::cos(p.yaw);
  const double s = std::sin(p.yaw);
  return {p.x + c * q.x - s * q.y, p.y + s * q.x + c * q.y};
}

bool GridInfo::same(const GridInfo & o) const
{
  return width == o.width && height == o.height &&
         std::abs(resolution - o.resolution) < 1e-9 &&
         std::abs(origin_x - o.origin_x) < 1e-6 && std::abs(origin_y - o.origin_y) < 1e-6;
}

bool GridInfo::to_cell(double x, double y, int & cx, int & cy) const
{
  const double fx = std::floor((x - origin_x) / resolution);
  const double fy = std::floor((y - origin_y) / resolution);
  if (fx < 0.0 || fy < 0.0 || fx >= width || fy >= height) {
    return false;
  }
  cx = static_cast<int>(fx);
  cy = static_cast<int>(fy);
  return true;
}

namespace
{

constexpr double kFar = 1e12;   // squared cells: "no wall anywhere"

// One line of the squared distance transform (Felzenszwalb & Huttenlocher):
// the lower envelope of the parabolas rooted at each cell, f in, d out.
void line_transform(const std::vector<double> & f, std::vector<double> & d,
                    std::vector<int> & v, std::vector<double> & z)
{
  const double inf = std::numeric_limits<double>::infinity();
  const int n = static_cast<int>(f.size());
  auto at = [](const std::vector<double> & a, int i) {return a[static_cast<std::size_t>(i)];};
  auto meet = [&](int q, int p) {
      return ((at(f, q) + double(q) * q) - (at(f, p) + double(p) * p)) / (2.0 * (q - p));
    };
  int k = 0;
  v[0] = 0;
  z[0] = -inf;
  z[1] = inf;
  for (int q = 1; q < n; ++q) {
    double s = meet(q, v[static_cast<std::size_t>(k)]);
    while (s <= z[static_cast<std::size_t>(k)]) {
      --k;
      s = meet(q, v[static_cast<std::size_t>(k)]);
    }
    ++k;
    v[static_cast<std::size_t>(k)] = q;
    z[static_cast<std::size_t>(k)] = s;
    z[static_cast<std::size_t>(k) + 1] = inf;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[static_cast<std::size_t>(k) + 1] < q) {
      ++k;
    }
    const int p = v[static_cast<std::size_t>(k)];
    d[static_cast<std::size_t>(q)] = double(q - p) * (q - p) + at(f, p);
  }
}

}  // namespace

std::vector<double> squared_distance_transform(const std::vector<std::uint8_t> & occupied,
                                               int width, int height)
{
  const std::size_t w = static_cast<std::size_t>(width);
  const std::size_t h = static_cast<std::size_t>(height);
  std::vector<double> grid(w * h);
  for (std::size_t i = 0; i < grid.size(); ++i) {
    grid[i] = occupied[i] ? 0.0 : kFar;
  }
  const std::size_t n = std::max(w, h);
  std::vector<double> f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  // columns
  f.resize(h);
  d.resize(h);
  for (std::size_t x = 0; x < w; ++x) {
    for (std::size_t y = 0; y < h; ++y) {
      f[y] = grid[y * w + x];
    }
    line_transform(f, d, v, z);
    for (std::size_t y = 0; y < h; ++y) {
      grid[y * w + x] = d[y];
    }
  }
  // rows
  f.resize(w);
  d.resize(w);
  for (std::size_t y = 0; y < h; ++y) {
    std::copy(grid.begin() + static_cast<std::ptrdiff_t>(y * w),
              grid.begin() + static_cast<std::ptrdiff_t>((y + 1) * w), f.begin());
    line_transform(f, d, v, z);
    std::copy(d.begin(), d.end(), grid.begin() + static_cast<std::ptrdiff_t>(y * w));
  }
  return grid;
}

void LikelihoodField::build(const GridInfo & info, const std::vector<int8_t> & cells,
                            double sigma, double max_dist)
{
  info_ = info;
  max_dist_ = max_dist;
  std::vector<std::uint8_t> occ(info.size());
  for (std::size_t i = 0; i < occ.size() && i < cells.size(); ++i) {
    occ[i] = cells[i] >= kOccupied ? 1 : 0;
  }
  const std::vector<double> d2 = squared_distance_transform(occ, info.width, info.height);
  dist_.resize(d2.size());
  like_.resize(d2.size());
  const double k = -0.5 / (sigma * sigma);
  for (std::size_t i = 0; i < d2.size(); ++i) {
    const double d = std::min(std::sqrt(d2[i]) * info.resolution, max_dist);
    dist_[i] = static_cast<float>(d);
    like_[i] = d >= max_dist ? 0.0f : static_cast<float>(std::exp(k * d * d));
  }
}

double LikelihoodField::distance(double x, double y) const
{
  int cx = 0;
  int cy = 0;
  if (dist_.empty() || !info_.to_cell(x, y, cx, cy)) {
    return max_dist_;
  }
  return dist_[info_.index(cx, cy)];
}

}  // namespace rover_localization
