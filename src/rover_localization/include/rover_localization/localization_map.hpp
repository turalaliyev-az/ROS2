// The map the robot localizes by: the saved map, kept up to date (no ROS).
//
// Things get brought into a mapped hall and others taken away, and the lidar
// may not be where it was when the map was made (it went from 25 to 60 cm
// up on 2026-12-22: it sees table tops now, not their legs). AMCL then fits
// the scan to a map that is no longer there. This map starts as the saved
// one and learns, from scans taken while the robot knows exactly where it is:
//
//  - a free cell hit again and again (add_after looks) holds something now;
//    something that moves is soon seen through again and never gets there,
//    and a learned cell seen through long enough is free again;
//  - a wall cell of the saved map seen through again and again
//    (remove_after looks), with no beam ending on it or next to it, is gone.
//    A beam grazing a wall that is still there passes through its edge
//    cells too, but other beams end on that wall right next to them, which
//    keeps them (hit_guard).
//
// A cell counts at most once per epoch, so standing still in front of
// something is not looking at it many times. Only localization uses this
// map: the saved map file, the tables and home on it, and what the
// planner keeps away from, stay as they were (a low box the 60 cm lidar
// sees over is gone for localization only).
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "rover_localization/field.hpp"

namespace rover_localization
{

struct KeeperConfig
{
  double epoch = 0.5;          // s: a cell counts at most once in this long
  double max_range = 6.0;      // m: beyond, beams are too sparse and too uncertain
  double free_margin = 0.15;   // m: a beam ending this far beyond a cell saw through it
  int add_after = 20;          // looks a free cell is hit (net) before it holds something
  int remove_after = 40;       // looks a wall cell is seen through (net) before it is gone
  int hit_weight = 1;          // free cells: seen through counts more than hit,
  int through_weight = 3;      // ...so things that move never stay
  int wall_hit_weight = 3;     // wall cells: the other way round
  int wall_through_weight = 1;
  double hit_guard = 10.0;     // s: a wall cell next to a recent hit is not seen through
  int near_wall_cells = 1;     // free cells this close to a wall stay free (localization noise)
};

class LocalizationMap
{
public:
  LocalizationMap(const GridInfo & info, const std::vector<int8_t> & base,
                  const KeeperConfig & cfg = {});

  /// Start from a localization map kept from before (same geometry); false if it isn't.
  bool restore(const std::vector<int8_t> & saved);
  /// Back to the saved map.
  void reset();

  /// One scan, the laser at `laser` (map frame), at time `now` (s).
  void integrate(const Pose2 & laser, const std::vector<float> & ranges, double angle_min,
                 double angle_increment, double range_min, double range_max, double now);

  const GridInfo & info() const {return info_;}
  /// The base map with what was learned: 100 added, 0 gone.
  const std::vector<int8_t> & map() const {return out_;}
  std::size_t added() const;
  std::size_t removed() const;
  /// Cells that differ from the map last marked published.
  std::size_t changed_since_publish() const;
  void mark_published() {published_ = out_;}

private:
  enum Kind : std::uint8_t {kFree = 0, kWall = 1, kNearWall = 2};

  void hit(std::size_t i, double now);
  void through(std::size_t i, double now);
  void update_out(std::size_t i);
  bool fresh(std::size_t i, double now);

  GridInfo info_;
  KeeperConfig cfg_;
  std::vector<int8_t> base_;
  std::vector<int8_t> out_;
  std::vector<int8_t> published_;
  std::vector<std::uint8_t> kind_;
  std::vector<std::int16_t> ev_;     // evidence: free cells hit, wall cells still there
  std::vector<float> last_;          // s: when the cell last counted
  std::vector<float> last_hit_;      // s: last beam ending on it or a neighbour
  double t0_ = -1.0;                 // s: the first scan (times kept relative, as floats)
};

}  // namespace rover_localization
