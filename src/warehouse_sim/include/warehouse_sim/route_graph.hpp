// The floor robot's route network: named nodes (stations, junctions) and
// directed edges with a speed limit, as AGV systems lay out their floors
// (VDA 5050 thinks in the same nodes and edges). No ROS here.
#pragma once

#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace warehouse_sim
{

struct GraphNode
{
  std::string name;
  double x = 0.0;
  double y = 0.0;
  double heading = std::numeric_limits<double>::quiet_NaN();   // to face on arrival (NaN: any)
};

struct GraphEdge
{
  int from = -1;
  int to = -1;
  double max_speed = 0.5;   // m/s
  bool reverse = false;     // driven backwards (out of the I/O bay)
  bool gated = false;       // may only start once the node is given leave (the I/O bay)
};

struct RouteStep
{
  int edge = -1;
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  double max_speed = 0.5;
  bool reverse = false;
  bool gated = false;
};

class RouteGraph
{
public:
  int add_node(const std::string & name, double x, double y,
    double heading = std::numeric_limits<double>::quiet_NaN());
  // Both directions, the same speed; a gated or reverse edge goes in one direction only.
  void add_lane(const std::string & a, const std::string & b, double max_speed);
  void add_edge(const std::string & from, const std::string & to, double max_speed,
    bool reverse, bool gated);

  int find(const std::string & name) const;
  const GraphNode & node(int i) const {return nodes_[static_cast<size_t>(i)];}
  const std::vector<GraphNode> & nodes() const {return nodes_;}
  const std::vector<GraphEdge> & edges() const {return edges_;}

  // The quickest route (time at each edge's speed limit), Dijkstra. Empty:
  // no route, or already there.
  std::vector<RouteStep> route(int from, int to) const;
  double length(const std::vector<RouteStep> & steps) const;

private:
  std::vector<GraphNode> nodes_;
  std::vector<GraphEdge> edges_;
};

// The warehouse floor around the rack (warehouse frame): receiving at the
// west end, dispatch at the east end, a lane in front of the aisle's fence,
// the park spot, and the I/O bay entered straight from below (heading +y).
struct FloorLayout
{
  double io_x = -0.60;
  double dock_y = -1.05;          // the rover's centre docked: its deck under the forks
  double predock_y = -1.90;
  double lane_y = -2.60;
  double receiving_x = -3.20;
  double dispatch_x = 4.50;
  double park_x = -2.20;
  double park_y = -1.50;
  double lane_speed = 0.60;
  double approach_speed = 0.30;
  double dock_speed = 0.15;
};

RouteGraph make_floor(const FloorLayout & f);

}  // namespace warehouse_sim
