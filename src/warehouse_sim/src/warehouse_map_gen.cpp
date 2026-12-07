// Draw the warehouse floor map for the rover from the shared configuration.
//
//   warehouse_map_gen <warehouse.yaml> <output prefix>
//
// writes <prefix>.pgm and <prefix>.yaml (map_server's format); the map frame
// is the warehouse frame.

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <string>

#include "warehouse_sim/floor_map.hpp"

namespace
{
template<typename T>
void read(const YAML::Node & n, const char * key, T & out)
{
  if (n && n[key]) {
    out = n[key].as<T>();
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "usage: warehouse_map_gen <warehouse.yaml> <output prefix>\n");
    return 2;
  }
  warehouse_sim::MapSpec spec;
  try {
    const YAML::Node p = YAML::LoadFile(argv[1])["/**"]["ros__parameters"];
    const YAML::Node r = p["rack"], f = p["floor"], b = p["bay"];
    read(r, "columns", spec.rack.columns);
    read(r, "levels", spec.rack.levels);
    read(r, "cell_width", spec.rack.cell_width);
    read(r, "cell_height", spec.rack.cell_height);
    read(r, "depth", spec.rack.depth);
    read(r, "x0", spec.rack.x0);
    read(r, "y0", spec.rack.y0);
    read(f, "io_x", spec.floor.io_x);
    read(f, "dock_y", spec.floor.dock_y);
    read(f, "predock_y", spec.floor.predock_y);
    read(f, "lane_y", spec.floor.lane_y);
    read(f, "receiving_x", spec.floor.receiving_x);
    read(f, "dispatch_x", spec.floor.dispatch_x);
    read(f, "park_x", spec.floor.park_x);
    read(f, "park_y", spec.floor.park_y);
    read(b, "half_width", spec.bay.half_width);
    read(b, "from_y", spec.bay.from_y);
    read(b, "fence_y", spec.bay.fence_y);
    read(b, "wall", spec.bay.wall);
  } catch (const YAML::Exception & e) {
    std::fprintf(stderr, "%s: %s\n", argv[1], e.what());
    return 1;
  }
  const warehouse_sim::OccupancyMap map = warehouse_sim::render_floor(spec);
  std::string error;
  if (!warehouse_sim::write_map(map, argv[2], error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  std::printf("%s.pgm: %d x %d cells, %.2f m each, origin (%.2f, %.2f)\n", argv[2], map.width,
    map.height, map.resolution, map.origin_x, map.origin_y);
  return 0;
}
