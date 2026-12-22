// Grid geometry, poses, and a likelihood field over a map (no ROS).
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace rover_localization
{

struct Pose2
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};

/// Angle into (-pi, pi].
double wrap(double a);
/// a * b: b given in a's frame.
Pose2 compose(const Pose2 & a, const Pose2 & b);
/// a^-1.
Pose2 inverse(const Pose2 & a);
/// Point q (in p's frame) in p's parent frame.
Point2 transform(const Pose2 & p, const Point2 & q);

/// A map's geometry, as nav_msgs/OccupancyGrid's info: row 0 at origin_y.
struct GridInfo
{
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;

  std::size_t size() const {return static_cast<std::size_t>(width) * static_cast<std::size_t>(height);}
  bool same(const GridInfo & o) const;
  /// The cell (x, y) falls in; false outside the grid.
  bool to_cell(double x, double y, int & cx, int & cy) const;
  std::size_t index(int cx, int cy) const
  {
    return static_cast<std::size_t>(cy) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(cx);
  }
};

/// Map value from which a cell is a wall (map_server's occupied_thresh 0.65).
constexpr int8_t kOccupied = 65;

/// Squared Euclidean distance (cells^2) from every cell to the nearest set
/// cell of `occupied` (exact, Felzenszwalb & Huttenlocher); huge where none.
std::vector<double> squared_distance_transform(const std::vector<std::uint8_t> & occupied,
                                               int width, int height);

/// Distance to the nearest wall and a Gaussian likelihood of a point there.
class LikelihoodField
{
public:
  void build(const GridInfo & info, const std::vector<int8_t> & cells, double sigma,
             double max_dist);
  bool empty() const {return like_.empty();}
  const GridInfo & info() const {return info_;}
  /// m to the nearest wall, max_dist outside the grid.
  double distance(double x, double y) const;
  /// exp(-d^2 / 2 sigma^2), 0 outside the grid.
  float likelihood(double x, double y) const
  {
    const double fx = (x - info_.origin_x) / info_.resolution;
    const double fy = (y - info_.origin_y) / info_.resolution;
    if (fx < 0.0 || fy < 0.0 || fx >= info_.width || fy >= info_.height) {
      return 0.0f;
    }
    return like_[info_.index(static_cast<int>(fx), static_cast<int>(fy))];
  }

private:
  GridInfo info_;
  std::vector<float> dist_;
  std::vector<float> like_;
  double max_dist_ = 1.0;
};

}  // namespace rover_localization
