#include "warehouse_sim/rack_index.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <utility>

#include "warehouse_sim/axis.hpp"

namespace warehouse_sim
{

double TravelModel::time(double dx, double dz) const
{
  return std::max(
    Axis::move_time(dx, x_speed, x_accel), Axis::move_time(dz, z_speed, z_accel));
}

RackIndex::RackIndex(const Rack & rack, const TravelModel & model)
: columns_(rack.geometry().columns), levels_(rack.geometry().levels), g_(rack.geometry()),
  model_(model)
{
  const size_t n = static_cast<size_t>(columns_) * static_cast<size_t>(levels_);
  coords_.resize(n);
  occ_.assign(n, 0);
  items_.resize(n);
  leaf_of_.assign(n, -1);
  for (int l = 0; l < levels_; ++l) {
    for (int c = 0; c < columns_; ++c) {
      coords_[index(c, l)] = CellPoint{rack.cell_x(c), rack.centre_y(), rack.shelf_z(l)};
    }
  }
  nodes_.reserve(2 * n);
  std::vector<int> cells(n);
  std::iota(cells.begin(), cells.end(), 0);
  root_ = build(cells, 0, n, -1);
  sync(rack);
}

int RackIndex::build(std::vector<int> & cells, size_t from, size_t to, int parent)
{
  const int id = static_cast<int>(nodes_.size());
  nodes_.emplace_back();
  Node n;
  n.parent = parent;
  n.xmin = n.zmin = std::numeric_limits<double>::infinity();
  n.xmax = n.zmax = -std::numeric_limits<double>::infinity();
  for (size_t i = from; i < to; ++i) {
    const CellPoint & p = coords_[static_cast<size_t>(cells[i])];
    n.xmin = std::min(n.xmin, p.x);
    n.xmax = std::max(n.xmax, p.x);
    n.zmin = std::min(n.zmin, p.z);
    n.zmax = std::max(n.zmax, p.z);
  }
  if (to - from == 1) {
    n.cell = cells[from];
    n.n_free = 1;            // sync() counts them for real
    leaf_of_[static_cast<size_t>(n.cell)] = id;
    nodes_[static_cast<size_t>(id)] = n;
    return id;
  }
  // Split the wider side at its median.
  const bool by_x = (n.xmax - n.xmin) >= (n.zmax - n.zmin);
  const size_t mid = (from + to) / 2;
  std::nth_element(cells.begin() + static_cast<long>(from), cells.begin() + static_cast<long>(mid),
    cells.begin() + static_cast<long>(to), [this, by_x](int a, int b) {
      const CellPoint & pa = coords_[static_cast<size_t>(a)];
      const CellPoint & pb = coords_[static_cast<size_t>(b)];
      return by_x ? pa.x < pb.x : pa.z < pb.z;
    });
  nodes_[static_cast<size_t>(id)] = n;
  const int left = build(cells, from, mid, id);
  const int right = build(cells, mid, to, id);
  Node & self = nodes_[static_cast<size_t>(id)];
  self.left = left;
  self.right = right;
  self.n_free = nodes_[static_cast<size_t>(left)].n_free + nodes_[static_cast<size_t>(right)].n_free;
  self.n_occupied = 0;
  return id;
}

bool RackIndex::cell_at(double x, double z, int & column, int & level) const
{
  const double fc = std::floor((x - g_.x0) / g_.cell_width);
  const double fl = std::round((z - g_.level0_z) / g_.cell_height);
  if (!std::isfinite(fc) || !std::isfinite(fl) || fc < 0 || fc >= columns_ || fl < 0 ||
    fl >= levels_)
  {
    return false;
  }
  column = static_cast<int>(fc);
  level = static_cast<int>(fl);
  return true;
}

void RackIndex::set(int column, int level, bool occupied, const std::string & item)
{
  const size_t i = static_cast<size_t>(index(column, level));
  const bool was = occ_[i] != 0;
  if (was == occupied && items_[i] == item) {
    return;
  }
  auto it = where_.find(items_[i]);
  if (it != where_.end() && it->second == static_cast<int>(i)) {
    where_.erase(it);
  }
  occ_[i] = occupied ? 1 : 0;
  items_[i] = occupied ? item : std::string();
  if (occupied && !item.empty()) {
    where_[item] = static_cast<int>(i);
  }
  if (was != occupied) {
    // Only the counts on the way up to the root change: O(log n).
    const int d = occupied ? 1 : -1;
    for (int n = leaf_of_[i]; n >= 0; n = nodes_[static_cast<size_t>(n)].parent) {
      nodes_[static_cast<size_t>(n)].n_occupied += d;
      nodes_[static_cast<size_t>(n)].n_free -= d;
    }
  }
}

void RackIndex::sync(const Rack & rack)
{
  for (int l = 0; l < levels_; ++l) {
    for (int c = 0; c < columns_; ++c) {
      const Cell & cell = rack.at(c, l);
      set(c, l, cell.occupied, cell.item);
    }
  }
}

double RackIndex::bound(const Node & n, double x, double z) const
{
  const double dx = std::max({0.0, n.xmin - x, x - n.xmax});
  const double dz = std::max({0.0, n.zmin - z, z - n.zmax});
  return model_.time(dx, dz);
}

bool RackIndex::better(double t, int cell, double best_t, int best_cell) const
{
  if (best_cell < 0) {
    return true;
  }
  constexpr double kTie = 1e-9;
  if (t < best_t - kTie) {
    return true;
  }
  // Equal times: the lower level, then the lower column (= the lower index).
  return t <= best_t + kTie && cell < best_cell;
}

RackIndex::Hit RackIndex::nearest(double x, double z, bool want_occupied) const
{
  Hit hit;
  auto wanted = [want_occupied](const Node & n) {
      return want_occupied ? n.n_occupied : n.n_free;
    };
  if (root_ < 0 || wanted(nodes_[static_cast<size_t>(root_)]) == 0) {
    return hit;
  }
  using Entry = std::pair<double, int>;   // (lower bound on the time, node)
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  open.emplace(bound(nodes_[static_cast<size_t>(root_)], x, z), root_);
  double best_t = std::numeric_limits<double>::infinity();
  int best_cell = -1;
  while (!open.empty()) {
    const auto [lb, id] = open.top();
    open.pop();
    // Everything left is at least this far: done (ties still checked).
    if (lb > best_t + 1e-9) {
      break;
    }
    ++hit.visited;
    const Node & n = nodes_[static_cast<size_t>(id)];
    if (n.cell >= 0) {
      // A leaf's box is the cell itself: the bound is its exact time.
      if (better(lb, n.cell, best_t, best_cell)) {
        best_t = lb;
        best_cell = n.cell;
      }
      continue;
    }
    for (const int child : {n.left, n.right}) {
      const Node & ch = nodes_[static_cast<size_t>(child)];
      if (wanted(ch) > 0) {
        open.emplace(bound(ch, x, z), child);
      }
    }
  }
  if (best_cell >= 0) {
    hit.found = true;
    hit.column = best_cell % columns_;
    hit.level = best_cell / columns_;
    hit.time = best_t;
  }
  return hit;
}

RackIndex::Hit RackIndex::nearest_brute(double x, double z, bool want_occupied) const
{
  Hit hit;
  double best_t = std::numeric_limits<double>::infinity();
  int best_cell = -1;
  for (size_t i = 0; i < occ_.size(); ++i) {
    ++hit.visited;
    if ((occ_[i] != 0) != want_occupied) {
      continue;
    }
    const double t = model_.time(std::abs(coords_[i].x - x), std::abs(coords_[i].z - z));
    if (better(t, static_cast<int>(i), best_t, best_cell)) {
      best_t = t;
      best_cell = static_cast<int>(i);
    }
  }
  if (best_cell >= 0) {
    hit.found = true;
    hit.column = best_cell % columns_;
    hit.level = best_cell / columns_;
    hit.time = best_t;
  }
  return hit;
}

bool RackIndex::find_item(const std::string & item, int & column, int & level) const
{
  const auto it = where_.find(item);
  if (it == where_.end()) {
    return false;
  }
  column = it->second % columns_;
  level = it->second / columns_;
  return true;
}

int RackIndex::count(bool occupied) const
{
  if (root_ < 0) {
    return 0;
  }
  const Node & r = nodes_[static_cast<size_t>(root_)];
  return occupied ? r.n_occupied : r.n_free;
}

}  // namespace warehouse_sim
