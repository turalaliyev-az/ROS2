#include "warehouse_sim/route_graph.hpp"

#include <algorithm>
#include <functional>
#include <queue>
#include <stdexcept>
#include <utility>

namespace warehouse_sim
{

int RouteGraph::add_node(const std::string & name, double x, double y, double heading)
{
  if (find(name) >= 0) {
    throw std::invalid_argument("route graph: node " + name + " exists");
  }
  nodes_.push_back(GraphNode{name, x, y, heading});
  return static_cast<int>(nodes_.size()) - 1;
}

void RouteGraph::add_edge(
  const std::string & from, const std::string & to, double max_speed, bool reverse, bool gated)
{
  const int a = find(from);
  const int b = find(to);
  if (a < 0 || b < 0 || a == b || !(max_speed > 0.0)) {
    throw std::invalid_argument("route graph: bad edge " + from + " -> " + to);
  }
  edges_.push_back(GraphEdge{a, b, max_speed, reverse, gated});
}

void RouteGraph::add_lane(const std::string & a, const std::string & b, double max_speed)
{
  add_edge(a, b, max_speed, false, false);
  add_edge(b, a, max_speed, false, false);
}

int RouteGraph::find(const std::string & name) const
{
  for (size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

std::vector<RouteStep> RouteGraph::route(int from, int to) const
{
  std::vector<RouteStep> steps;
  const int n = static_cast<int>(nodes_.size());
  if (from < 0 || to < 0 || from >= n || to >= n || from == to) {
    return steps;
  }
  std::vector<double> cost(static_cast<size_t>(n), std::numeric_limits<double>::infinity());
  std::vector<int> via(static_cast<size_t>(n), -1);   // the edge that reached it
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  cost[static_cast<size_t>(from)] = 0.0;
  open.emplace(0.0, from);
  while (!open.empty()) {
    const auto [c, u] = open.top();
    open.pop();
    if (c > cost[static_cast<size_t>(u)]) {
      continue;
    }
    if (u == to) {
      break;
    }
    for (size_t e = 0; e < edges_.size(); ++e) {
      const GraphEdge & ed = edges_[e];
      if (ed.from != u) {
        continue;
      }
      const GraphNode & a = nodes_[static_cast<size_t>(ed.from)];
      const GraphNode & b = nodes_[static_cast<size_t>(ed.to)];
      const double t = c + std::hypot(b.x - a.x, b.y - a.y) / ed.max_speed;
      if (t < cost[static_cast<size_t>(ed.to)]) {
        cost[static_cast<size_t>(ed.to)] = t;
        via[static_cast<size_t>(ed.to)] = static_cast<int>(e);
        open.emplace(t, ed.to);
      }
    }
  }
  if (via[static_cast<size_t>(to)] < 0) {
    return steps;
  }
  for (int v = to; v != from; ) {
    const GraphEdge & ed = edges_[static_cast<size_t>(via[static_cast<size_t>(v)])];
    const GraphNode & a = nodes_[static_cast<size_t>(ed.from)];
    const GraphNode & b = nodes_[static_cast<size_t>(ed.to)];
    steps.push_back(RouteStep{via[static_cast<size_t>(v)], a.x, a.y, b.x, b.y, ed.max_speed,
        ed.reverse, ed.gated});
    v = ed.from;
  }
  std::reverse(steps.begin(), steps.end());
  return steps;
}

double RouteGraph::length(const std::vector<RouteStep> & steps) const
{
  double l = 0.0;
  for (const RouteStep & s : steps) {
    l += std::hypot(s.x1 - s.x0, s.y1 - s.y0);
  }
  return l;
}

RouteGraph make_floor(const FloorLayout & f)
{
  const double up = M_PI / 2.0;
  RouteGraph g;
  g.add_node("receiving", f.receiving_x, f.lane_y, M_PI);
  g.add_node("j_park", f.park_x, f.lane_y);
  g.add_node("park", f.park_x, f.park_y, up);
  g.add_node("j_io", f.io_x, f.lane_y);
  g.add_node("predock", f.io_x, f.predock_y, up);
  g.add_node("io", f.io_x, f.dock_y, up);
  g.add_node("dispatch", f.dispatch_x, f.lane_y, 0.0);
  g.add_lane("receiving", "j_park", f.lane_speed);
  g.add_lane("j_park", "park", f.approach_speed);
  g.add_lane("j_park", "j_io", f.lane_speed);
  g.add_lane("j_io", "predock", f.approach_speed);
  g.add_lane("j_io", "dispatch", f.lane_speed);
  // Into the bay nose first, out of it backwards; both only once the bay
  // side says so (no forks in the bay going in, undocked going out).
  g.add_edge("predock", "io", f.dock_speed, false, true);
  g.add_edge("io", "predock", f.dock_speed, true, true);
  return g;
}

}  // namespace warehouse_sim
