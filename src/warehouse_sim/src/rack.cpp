#include "warehouse_sim/rack.hpp"

#include <cstdio>
#include <random>
#include <stdexcept>

namespace warehouse_sim
{

Rack::Rack(const RackGeometry & geometry)
: g_(geometry)
{
  if (g_.columns < 1 || g_.levels < 1 || g_.columns > 255 || g_.levels > 255) {
    throw std::invalid_argument("rack: columns and levels must be 1..255");
  }
  cells_.resize(static_cast<size_t>(g_.columns) * static_cast<size_t>(g_.levels));
}

bool Rack::valid(int column, int level) const
{
  return column >= 0 && column < g_.columns && level >= 0 && level < g_.levels;
}

Cell & Rack::at(int column, int level)
{
  if (!valid(column, level)) {
    throw std::out_of_range("rack: no such cell");
  }
  return cells_[static_cast<size_t>(level) * g_.columns + column];
}

const Cell & Rack::at(int column, int level) const
{
  if (!valid(column, level)) {
    throw std::out_of_range("rack: no such cell");
  }
  return cells_[static_cast<size_t>(level) * g_.columns + column];
}

double Rack::cell_x(int column) const
{
  return g_.x0 + (column + 0.5) * g_.cell_width;
}

double Rack::shelf_z(int level) const
{
  return g_.level0_z + level * g_.cell_height;
}

int Rack::fill(double ratio, unsigned seed)
{
  clear();
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  int n = 0;
  for (int level = 0; level < g_.levels; ++level) {
    for (int column = 0; column < g_.columns; ++column) {
      if (uni(rng) < ratio) {
        char name[16];
        std::snprintf(name, sizeof(name), "KLT-%04d", ++n);
        Cell & c = at(column, level);
        c.occupied = true;
        c.item = name;
      }
    }
  }
  return n;
}

int Rack::occupied_count() const
{
  int n = 0;
  for (const Cell & c : cells_) {
    n += c.occupied ? 1 : 0;
  }
  return n;
}

void Rack::clear()
{
  for (Cell & c : cells_) {
    c = Cell{};
  }
}

}  // namespace warehouse_sim
