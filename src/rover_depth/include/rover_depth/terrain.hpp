// What the depth camera sees means for driving, in the robot's frame, once
// the floor is calibrated (floor_calib): floor, a threshold the robot rolls
// over, an obstacle, something high enough to pass under, or a drop.
//
// It works on the depth image, pixel by pixel, because a drop is mostly what
// the camera does NOT see. Each pixel's ray, if it points down, should meet
// the floor at a known depth. If it goes further (it sees a lower floor) or
// nothing comes back where the floor should have been near (stairs down, a
// platform's edge, a hole: from 20 cm up the treads below are out of sight),
// the floor is not there. Where the ray crosses the floor's level is then
// reported as an obstacle point, so the costmaps and the collision monitor
// keep the robot short of it.
//
// The robot's size decides the rest: points above its height are not
// obstacles (it passes under a table top), points up to max_step are a
// threshold it rolls over, and the narrowest opening ahead is measured
// against its width. No ROS here.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "rover_depth/lie.hpp"

namespace rover_depth
{

// A depth image: z-depth in metres per pixel, 0 where nothing came back.
struct DepthImage
{
  int width = 0, height = 0;
  double fx = 1.0, fy = 1.0, cx = 0.0, cy = 0.0;
  std::vector<float> depth;
};

// The image's valid points in the camera's (optical) frame, every `stride` pixels.
std::vector<lie::Vec3> image_points(
  const DepthImage & img, int stride = 1, double min_depth = 0.0, double max_depth = 1e9);

struct TerrainConfig
{
  double half_width = 0.375;     // m: the robot's body, centre line to its side
  double padding = 0.02;         // m: kept clear on each side
  double robot_height = 1.5;     // m: its highest point; above this it passes under
  double floor_tol = 0.015;      // m: this close to the floor is floor
  double max_step = 0.02;        // m: a threshold up to this high is rolled over
  double min_drop = 0.04;        // m: this far below the floor is a drop
  double min_depth = 0.3;        // m: the camera's own minimum (a D435 sees nothing nearer)
  double max_depth = 4.0;        // m: depths beyond are too noisy to use
  double max_range = 3.0;        // m: from the camera, horizontally
  // Nothing back where the floor should be, this near: no floor there. Far
  // out, a dark or shiny floor can also return nothing, so not beyond this.
  bool no_return_is_drop = true;
  double no_return_range = 0.8;  // m: of the expected floor point from the camera, horizontally
  int border = 2;                // pixels at the image's edges that never answer
  // A stereo camera's left band (the left imager sees what the right cannot):
  // fx * baseline / depth pixels wide. D435: 50 mm. 0: none.
  double stereo_baseline = 0.05;
  double band_margin = 10.0;     // pixels: the band's edge is ragged (seen on the robot)
  // A glossy floor mirrors what stands on it: those points lie below the
  // floor like a drop does. One whose mirror image above the floor is seen
  // at that very depth is a reflection, not a drop; and missing returns
  // within reflection_guard pixels of a reflection are the same mirror image.
  bool reject_reflections = true;
  double reflection_tolerance_px = 0.5;   // disparity, in the image's pixels
  int reflection_guard = 6;
  double cell = 0.05;            // m: a hazard needs min_support pixels in its cell
  int min_support = 4;
  double edge_mark_height = 0.10;   // m: drops are reported as obstacle points this high
  double corridor_to = 2.5;      // m ahead (from the robot's centre): openings checked to here
  double slice = 0.10;           // m: the opening is measured per slice ahead
  double search = 1.5;           // m: each side of the centre line
  int stride = 1;                // pixels
};

enum class Stairs { None, Up, Down };

struct TerrainReport
{
  static constexpr double kNone = std::numeric_limits<double>::infinity();
  // Distances are from the robot's centre (base frame), in the plane.
  double drop_dist = kNone;           // the nearest place the floor is missing
  double drop_x = 0.0, drop_y = 0.0;
  double drop_depth = 0.0;            // m below the floor seen beyond it (0: nothing seen)
  bool drop_seen = false;             // a lower surface was seen (not only no return)
  double threshold_dist = kNone;      // the nearest threshold it rolls over
  double threshold_height = 0.0;
  double obstacle_dist = kNone;       // the nearest obstacle (below its height)
  double obstacle_height = 0.0;       // the top of that obstacle's cell
  Stairs stairs = Stairs::None;
  double stairs_dist = kNone;
  int stairs_steps = 0;
  double stairs_rise = 0.0;
  double opening = kNone;             // the narrowest free width ahead (seen slices only)
  double opening_x = 0.0;
  bool opening_fits = true;
  double overhead = kNone;            // the lowest thing above its height over its path
  double overhead_x = 0.0;
  int floor_points = 0, obstacle_points = 0, drop_points = 0;
  int reflection_points = 0;          // a glossy floor's mirror images (rejected)
};

struct TerrainResult
{
  TerrainReport report;
  std::vector<lie::Vec3> obstacles;   // base frame: obstacles
  std::vector<lie::Vec3> drops;       // base frame: drop marks (edge_mark_height up)
  std::vector<lie::Vec3> floor;       // base frame: the floor (for clearing)
};

// What the camera saw but cannot see now. A D435 sees nothing nearer than
// ~30 cm, and only ahead: an obstacle the robot drives up to slips out of the
// image just before it is reached, and the collision monitor (no memory of its
// own) would let the robot drive on into it - which happened on 2026-12-09
// with a 25 cm box under the lidar's plane. Obstacles are kept in a fixed
// (odometry) frame while they are out of sight and near the robot; once the
// camera sees their place again, what it sees there now wins.
// Whether the camera (T_cf: camera <- fixed frame) sees the place p (fixed
// frame) now: in front of it, beyond its minimum depth, inside the image
// (margin pixels), and nothing nearer in front of it. No return there is not
// seeing (a black box returns nothing either).
bool in_view(const DepthImage & img, const lie::SE3 & T_cf, const lie::Vec3 & p,
  double min_depth, int margin = 4);

struct ObstacleMemoryConfig
{
  double cell = 0.05;        // m
  double radius = 1.5;       // m from the robot: further, forgotten
  double max_age = 60.0;     // s out of sight: forgotten
  // m: lower points are not remembered. A few centimetres is what a pitching
  // body (a cable cover under a wheel) can misplace the floor by, and a
  // remembered point stays until the camera sees its place again, which it
  // cannot from up close: a phantom one locks the robot in place. A real
  // obstacle that low stays marked while in view.
  double min_height = 0.04;
  // The robot's outline (base frame): a remembered point inside it is
  // stale or already touching, and would only lock the robot in place.
  double front = 0.32, back = -0.32, half_width = 0.36;
};

class ObstacleMemory
{
public:
  using Config = ObstacleMemoryConfig;

  explicit ObstacleMemory(const Config & cfg = Config()) : cfg_(cfg) {}

  // t: seconds; seen: this frame's obstacle points (fixed frame); visible:
  // whether the camera sees a place now; odom_base: the robot's pose.
  // Returns the remembered points to add (fixed frame), out of sight now.
  template<typename Visible>
  std::vector<lie::Vec3> update(
    double t, const std::vector<lie::Vec3> & seen, const Visible & visible,
    const lie::SE3 & odom_base);

  size_t size() const {return cells_.size();}

private:
  struct Cell
  {
    double x, y, top, last;
  };
  Config cfg_;
  std::vector<std::pair<int64_t, Cell>> cells_;   // sorted by key
};

// A drop must hold still: seen in at least `need` of the last `frames` depth
// frames at the same place of a fixed frame (odometry), so the robot's own
// motion does not move it. A glint, a person's passing reflection, a ragged
// patch flickers; an edge stays.
class DropVote
{
public:
  explicit DropVote(double cell = 0.05, int frames = 3, int need = 2)
  : cell_(cell), frames_(frames), need_(need) {}

  // marks: this frame's drop marks in the fixed frame. Returns, for each,
  // whether it is confirmed.
  std::vector<bool> update(const std::vector<lie::Vec3> & marks);

private:
  double cell_;
  int frames_, need_;
  std::vector<std::vector<int64_t>> history_;   // newest last, each sorted
};

int64_t cell_key(double x, double y, double size);

template<typename Visible>
std::vector<lie::Vec3> ObstacleMemory::update(
  double t, const std::vector<lie::Vec3> & seen, const Visible & visible,
  const lie::SE3 & odom_base)
{
  const lie::SE3 base_odom = odom_base.inverse();
  // Forget what the camera can see again (it is authoritative there), what is
  // far, old, or inside the robot.
  std::vector<std::pair<int64_t, Cell>> kept;
  kept.reserve(cells_.size() + seen.size());
  for (const auto & kc : cells_) {
    const Cell & c = kc.second;
    const lie::Vec3 p(c.x, c.y, c.top);
    const lie::Vec3 b = base_odom * p;
    const bool inside = b.x() < cfg_.front && b.x() > cfg_.back &&
      std::abs(b.y()) < cfg_.half_width;
    if (visible(p) || inside || std::hypot(b.x(), b.y()) > cfg_.radius ||
      t - c.last > cfg_.max_age)
    {
      continue;
    }
    kept.push_back(kc);
  }
  // What it sees now, refreshed.
  for (const lie::Vec3 & p : seen) {
    if (p.z() < cfg_.min_height) {
      continue;
    }
    const int64_t k = cell_key(p.x(), p.y(), cfg_.cell);
    kept.emplace_back(k, Cell{p.x(), p.y(), p.z(), t});
  }
  // One per cell: the newest; equal age, the highest.
  std::stable_sort(kept.begin(), kept.end(), [](const auto & a, const auto & b) {
      return a.first < b.first;
    });
  cells_.clear();
  for (const auto & kc : kept) {
    if (!cells_.empty() && cells_.back().first == kc.first) {
      Cell & c = cells_.back().second;
      if (kc.second.last > c.last || (kc.second.last == c.last && kc.second.top > c.top)) {
        c = kc.second;
      }
      continue;
    }
    cells_.push_back(kc);
  }
  std::vector<lie::Vec3> out;
  for (const auto & kc : cells_) {
    if (kc.second.last < t) {   // not seen this frame: remembered only
      out.emplace_back(kc.second.x, kc.second.y, kc.second.top);
    }
  }
  return out;
}

// T_bc: base <- camera (calibrated).
TerrainResult analyse(const DepthImage & img, const lie::SE3 & T_bc, const TerrainConfig & cfg);

const char * stairs_name(Stairs s);

}  // namespace rover_depth
