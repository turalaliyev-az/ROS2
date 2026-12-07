// The rack: a steel structure bolted to the floor, columns x levels cells, one
// standard box (VDA KLT 400 x 300 mm) per cell. No ROS here.
//
// Warehouse frame: x along the rack (column 0 at the I/O end), y from the
// aisle into the rack, z up from the floor. (x0, y0) is the rack's front
// corner at column 0.
#pragma once

#include <string>
#include <vector>

namespace warehouse_sim
{

struct RackGeometry
{
  int columns = 10;
  int levels = 10;
  double cell_width = 0.50;    // along x, between upright centres (m)
  double cell_height = 0.35;   // between shelf surfaces (m)
  double depth = 0.45;         // along y (m)
  double x0 = 0.0;
  double y0 = 0.0;
  double level0_z = 0.10;      // surface of the bottom shelf (m)
};

struct BoxSize
{
  double length = 0.40;        // along x in the rack
  double width = 0.30;         // along y
  double height = 0.22;
};

struct Cell
{
  bool occupied = false;
  std::string item;
};

class Rack
{
public:
  explicit Rack(const RackGeometry & geometry);

  const RackGeometry & geometry() const {return g_;}
  bool valid(int column, int level) const;
  Cell & at(int column, int level);
  const Cell & at(int column, int level) const;

  // Centre of a cell along x, and the surface a box rests on.
  double cell_x(int column) const;
  double shelf_z(int level) const;
  // Middle of the rack's depth (where a stored box's centre is).
  double centre_y() const {return g_.y0 + g_.depth / 2.0;}

  // Fill about `ratio` of the cells, reproducibly from `seed`; boxes are
  // named KLT-0001.. in cell order. Returns the number of boxes.
  int fill(double ratio, unsigned seed);
  int occupied_count() const;
  void clear();

private:
  RackGeometry g_;
  std::vector<Cell> cells_;
};

}  // namespace warehouse_sim
