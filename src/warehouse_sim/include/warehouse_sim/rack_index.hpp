// The rack as matrices, and a k-d tree over its cells. No ROS here.
//
//   coordinates   x, y, z of every cell (where a box in it sits), row-major:
//                 index = level * columns + column
//   occupancy     0 / 1 per cell
//   item index    box id -> cell, a hash map
//
// Direct addressing is O(1) both ways: a cell's coordinates by index, and the
// cell under a point by the rack's regular pitch (no search). Searches for the
// cell the stacker reaches soonest go through a 2-D k-d tree over (x, z):
// every node keeps its bounding box and how many free and occupied cells lie
// under it, so branch and bound skips whole branches with none of the wanted
// kind, and a branch whose box is already farther (in time) than the best so
// far. The distance is the stacker's travel time: travel and lift run at the
// same time, so it is the larger of the two axis times, each a trapezoidal
// move. That is monotone in |dx| and |dz|, so the time to a node's box is a
// valid lower bound for everything inside it.
#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "warehouse_sim/rack.hpp"

namespace warehouse_sim
{

struct TravelModel
{
  double x_speed = 2.0, x_accel = 1.0;
  double z_speed = 1.0, z_accel = 1.0;
  // Rest-to-rest time for a move of dx along the rail and dz in height.
  double time(double dx, double dz) const;
};

struct CellPoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

class RackIndex
{
public:
  struct Hit
  {
    bool found = false;
    int column = -1;
    int level = -1;
    double time = 0.0;
    unsigned visited = 0;      // tree nodes looked at
  };

  RackIndex(const Rack & rack, const TravelModel & model);

  int columns() const {return columns_;}
  int levels() const {return levels_;}
  int index(int column, int level) const {return level * columns_ + column;}
  const CellPoint & coord(int column, int level) const {return coords_[index(column, level)];}
  const std::vector<CellPoint> & coordinates() const {return coords_;}
  const std::vector<uint8_t> & occupancy() const {return occ_;}
  bool occupied(int column, int level) const {return occ_[index(column, level)] != 0;}

  // The cell whose box position is nearest to (x, z) within its pitch; false
  // outside the rack. O(1): the rack is a regular grid.
  bool cell_at(double x, double z, int & column, int & level) const;

  // Keep in step with the rack: one cell, or all of it.
  void set(int column, int level, bool occupied, const std::string & item);
  void sync(const Rack & rack);

  // The free (want_occupied false) or occupied cell the stacker, standing at
  // (x, z), reaches soonest. Ties go to the lower level, then the lower column.
  Hit nearest(double x, double z, bool want_occupied) const;
  // The same by looking at every cell (the reference the tree must match).
  Hit nearest_brute(double x, double z, bool want_occupied) const;

  bool find_item(const std::string & item, int & column, int & level) const;
  int count(bool occupied) const;

private:
  struct Node
  {
    double xmin, xmax, zmin, zmax;
    int left = -1, right = -1, parent = -1;
    int cell = -1;               // leaf: the cell's index
    int n_occupied = 0, n_free = 0;
  };

  int build(std::vector<int> & cells, size_t from, size_t to, int parent);
  double bound(const Node & n, double x, double z) const;
  bool better(double t, int cell, double best_t, int best_cell) const;

  int columns_;
  int levels_;
  RackGeometry g_;
  TravelModel model_;
  std::vector<CellPoint> coords_;
  std::vector<uint8_t> occ_;
  std::vector<std::string> items_;
  std::unordered_map<std::string, int> where_;
  std::vector<Node> nodes_;
  std::vector<int> leaf_of_;     // cell index -> its leaf node
  int root_ = -1;
};

}  // namespace warehouse_sim
