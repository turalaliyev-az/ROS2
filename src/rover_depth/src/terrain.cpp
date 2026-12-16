#include "rover_depth/terrain.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace rover_depth
{

using lie::SE3;
using lie::Vec3;

namespace
{

enum Kind : uint8_t { kFloor, kThreshold, kObstacle, kDrop, kKinds };

struct Cell
{
  int count[kKinds] = {0, 0, 0, 0};
  double top = -1e9;   // highest obstacle point in the cell
};

int64_t key(double x, double y, double size)
{
  const auto ix = static_cast<int64_t>(std::floor(x / size));
  const auto iy = static_cast<int64_t>(std::floor(y / size));
  return (ix << 32) ^ (iy & 0xffffffff);
}

struct Point
{
  Vec3 p;          // the point (for a drop: where its ray crosses the floor's level)
  Kind kind;
  double depth;    // drops: how far below the floor the camera saw
};

// Vertical faces in the corridor (x bins with a tall spread of points): the
// risers of stairs going up stand one behind the other, each starting where
// the one before ends. Above the camera's height the treads are out of sight,
// so the risers are what tell stairs up.
void find_stairs_up(const std::vector<Point> & pts, const TerrainConfig & cfg, TerrainReport & r)
{
  constexpr double kBin = 0.03;
  struct Bin
  {
    double zmin = 1e9, zmax = -1e9;
    int n = 0;
  };
  std::unordered_map<int, Bin> bins;
  const double corridor = cfg.half_width + 0.3;
  for (const Point & q : pts) {
    if (q.kind != kObstacle || std::abs(q.p.y()) > corridor || q.p.z() > 1.2) {
      continue;
    }
    Bin & b = bins[static_cast<int>(std::floor(q.p.x() / kBin))];
    b.zmin = std::min(b.zmin, q.p.z());
    b.zmax = std::max(b.zmax, q.p.z());
    ++b.n;
  }
  struct Face
  {
    double x, zmin, zmax;
  };
  std::vector<std::pair<int, Bin>> sorted(bins.begin(), bins.end());
  std::sort(sorted.begin(), sorted.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  std::vector<Face> faces;
  for (const auto & [ix, b] : sorted) {
    if (b.n < cfg.min_support || b.zmax - b.zmin < 0.06) {
      continue;
    }
    const double x = (ix + 0.5) * kBin;
    if (!faces.empty() && x - faces.back().x < 0.08 &&
      std::abs(b.zmin - faces.back().zmin) < 0.04)
    {
      faces.back().zmax = std::max(faces.back().zmax, b.zmax);   // the same face, thick
      continue;
    }
    faces.push_back(Face{x, b.zmin, b.zmax});
  }
  // A run of risers: each 10-23 cm high, 15-45 cm behind the last, starting
  // where it ended; the first one from the floor.
  for (size_t i = 0; i < faces.size(); ++i) {
    if (faces[i].zmin > cfg.max_step + 0.04) {
      continue;
    }
    size_t steps = 1;
    double rise_sum = faces[i].zmax - faces[i].zmin;
    bool ok = rise_sum >= 0.10 && rise_sum <= 0.25;
    for (size_t j = i + 1; ok && j < faces.size(); ++j) {
      const Face & a = faces[j - 1];
      const Face & b = faces[j];
      const double run = b.x - a.x;
      const double rise = b.zmax - b.zmin;
      if (run < 0.15 || run > 0.45 || std::abs(b.zmin - a.zmax) > 0.05) {
        break;
      }
      if (rise < 0.08) {   // the top riser may be cut off by the camera's view
        break;
      }
      ++steps;
      rise_sum += std::min(rise, 0.25);
    }
    if (ok && steps >= 2) {
      r.stairs = Stairs::Up;
      r.stairs_dist = faces[i].x;
      r.stairs_steps = static_cast<int>(steps);
      r.stairs_rise = rise_sum / static_cast<double>(steps);
      return;
    }
  }
}

// Stairs going down: the treads beyond the edge are seen from above, as
// levels of points below the floor, 10-23 cm apart.
void find_stairs_down(const std::vector<Point> & pts, const TerrainConfig & cfg, TerrainReport & r)
{
  constexpr double kBin = 0.02;
  std::unordered_map<int, int> hist;
  const double corridor = cfg.half_width + 0.3;
  for (const Point & q : pts) {
    if (q.kind == kDrop && q.depth > 0.0 && std::abs(q.p.y()) <= corridor) {   // seen, not missing
      ++hist[static_cast<int>(std::floor(q.depth / kBin))];
    }
  }
  std::vector<std::pair<int, int>> bins(hist.begin(), hist.end());
  std::sort(bins.begin(), bins.end());
  // Levels: runs of populated bins, each taken at its weighted centre.
  std::vector<double> levels;
  double sum = 0.0;
  int count = 0, last = -100;
  auto close_level = [&]() {
      if (count >= 3 * cfg.min_support) {
        levels.push_back(sum / count);
      }
      sum = 0.0;
      count = 0;
    };
  for (const auto & [b, n] : bins) {
    if (n < cfg.min_support) {
      continue;
    }
    if (b - last > 1) {
      close_level();
    }
    sum += (b + 0.5) * kBin * n;
    count += n;
    last = b;
  }
  close_level();
  if (levels.size() < 2 || levels[0] < 0.08 || levels[0] > 0.25) {
    return;
  }
  size_t steps = 1;
  for (size_t i = 1; i < levels.size(); ++i) {
    const double rise = levels[i] - levels[i - 1];
    if (rise < 0.08 || rise > 0.25) {
      break;
    }
    ++steps;
  }
  if (steps >= 2) {
    r.stairs = Stairs::Down;
    r.stairs_dist = r.drop_dist;
    r.stairs_steps = static_cast<int>(steps);
    r.stairs_rise = levels[steps - 1] / static_cast<double>(steps);
  }
}

}  // namespace

int64_t cell_key(double x, double y, double size) {return key(x, y, size);}

bool in_view(const DepthImage & img, const SE3 & T_cf, const Vec3 & p, double min_depth, int margin)
{
  const Vec3 q = T_cf * p;
  if (q.z() < min_depth + 0.05) {
    return false;
  }
  const double u = img.fx * q.x() / q.z() + img.cx;
  const double v = img.fy * q.y() / q.z() + img.cy;
  if (u < margin || v < margin || u > img.width - 1 - margin || v > img.height - 1 - margin) {
    return false;
  }
  const double s = img.depth[static_cast<size_t>(std::lround(v)) * img.width +
    static_cast<size_t>(std::lround(u))];
  if (!(s > 0.0) || !std::isfinite(s)) {
    return false;
  }
  return s > q.z() - 0.10;   // nothing standing in front of it
}

std::vector<bool> DropVote::update(const std::vector<Vec3> & marks)
{
  std::vector<int64_t> now;
  now.reserve(marks.size());
  for (const Vec3 & m : marks) {
    now.push_back(key(m.x(), m.y(), cell_));
  }
  std::sort(now.begin(), now.end());
  now.erase(std::unique(now.begin(), now.end()), now.end());
  history_.push_back(now);
  while (static_cast<int>(history_.size()) > frames_) {
    history_.erase(history_.begin());
  }
  auto near_in = [&](const std::vector<int64_t> & cells, double x, double y) {
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (std::binary_search(cells.begin(), cells.end(),
            key(x + dx * cell_, y + dy * cell_, cell_)))
          {
            return true;
          }
        }
      }
      return false;
    };
  std::vector<bool> ok(marks.size(), false);
  for (size_t i = 0; i < marks.size(); ++i) {
    int frames = 0;
    for (const auto & cells : history_) {
      frames += near_in(cells, marks[i].x(), marks[i].y()) ? 1 : 0;
    }
    ok[i] = frames >= need_;
  }
  return ok;
}

const char * stairs_name(Stairs s)
{
  switch (s) {
    case Stairs::Up: return "up";
    case Stairs::Down: return "down";
    default: return "none";
  }
}

std::vector<Vec3> image_points(const DepthImage & img, int stride, double min_depth, double max_depth)
{
  std::vector<Vec3> out;
  const int step = std::max(1, stride);
  out.reserve(img.depth.size() / static_cast<size_t>(step * step));
  for (int v = 0; v < img.height; v += step) {
    for (int u = 0; u < img.width; u += step) {
      const double s = img.depth[static_cast<size_t>(v) * img.width + u];
      if (s > min_depth && s < max_depth && std::isfinite(s)) {
        out.emplace_back((u - img.cx) / img.fx * s, (v - img.cy) / img.fy * s, s);
      }
    }
  }
  return out;
}

TerrainResult analyse(const DepthImage & img, const lie::SE3 & T_bc, const TerrainConfig & cfg)
{
  TerrainResult out;
  TerrainReport & r = out.report;
  const double need = cfg.half_width + cfg.padding;
  const Vec3 camera = T_bc.t;
  const double hfov = 2.0 * std::atan(0.5 * img.width / img.fx);

  // 1. What each pixel says. Its ray: camera + s D, s the depth (D's optical z is 1).
  const int W = img.width, H = img.height;
  auto depth_at = [&](int u, int v) {return img.depth[static_cast<size_t>(v) * W + u];};
  auto valid_depth = [&](double s) {
      return s > cfg.min_depth && s < cfg.max_depth && std::isfinite(s);
    };
  const SE3 T_cb = T_bc.inverse();
  // Is p (below the floor) a reflection in a glossy floor? Its mirror image
  // across the floor (a reflection: an isometry of determinant -1) would be a
  // real surface above the floor, and the camera would see that surface at
  // exactly that depth. A lower floor beyond a real edge has nothing there.
  auto reflection = [&](const Vec3 & p) {
      const Vec3 q = T_cb * Vec3(p.x(), p.y(), -p.z());
      if (q.z() <= cfg.min_depth) {
        return false;
      }
      const int u0 = static_cast<int>(std::lround(img.fx * q.x() / q.z() + img.cx));
      const int v0 = static_cast<int>(std::lround(img.fy * q.y() / q.z() + img.cy));
      // A stereo camera's error is about constant in disparity (fx B / depth),
      // not in depth: compare there, half a pixel either way.
      const double fb = img.fx * (cfg.stereo_baseline > 0.0 ? cfg.stereo_baseline : 0.05);
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          const int u = u0 + du, v = v0 + dv;
          if (u >= 0 && v >= 0 && u < W && v < H) {
            const double s = depth_at(u, v);
            if (s > cfg.min_depth && std::isfinite(s) &&
              std::abs(fb / s - fb / q.z()) < cfg.reflection_tolerance_px)
            {
              return true;
            }
          }
        }
      }
      return false;
    };

  std::vector<Point> pts;
  pts.reserve(img.depth.size());
  // Pixels with nothing back where a near floor should have answered, decided
  // after the pass: only dense ones, away from any reflection, count.
  std::vector<uint8_t> missing(static_cast<size_t>(W) * H, 0), mirrored(missing.size(), 0);
  std::vector<uint8_t> seen(missing.size(), 0);
  std::vector<float> seen_depth(missing.size(), 0.0f);
  std::vector<Vec3> missing_at(missing.size());   // where the floor should have been
  const int step = std::max(1, cfg.stride);
  for (int v = 0; v < H; v += step) {
    for (int u = 0; u < W; u += step) {
      const Vec3 D = T_bc.R * Vec3((u - img.cx) / img.fx, (v - img.cy) / img.fy, 1.0);
      // Where the ray should meet the floor, if it points down at all.
      double s_floor = -1.0;
      Vec3 e = Vec3::Zero();
      if (D.z() < -1e-6) {
        s_floor = -camera.z() / D.z();
        e = camera + s_floor * D;
        e.z() = 0.0;
      }
      const double e_range = std::hypot(e.x() - camera.x(), e.y() - camera.y());
      const double s = depth_at(u, v);
      const size_t i = static_cast<size_t>(v) * W + u;
      // Anything back at all: even too far to measure by, a far return where a
      // near floor should be says the ray went past the floor's level.
      if (!(s > cfg.min_depth && std::isfinite(s))) {
        // The image's border, and the stereo camera's band on its left where the
        // left imager sees what the right one cannot (fx B / depth pixels wide),
        // never answer: not a drop.
        const bool border = u < cfg.border || v < cfg.border || u >= W - cfg.border ||
          v >= H - cfg.border;
        const bool band = s_floor > 0.0 &&
          u < img.fx * cfg.stereo_baseline / s_floor + cfg.band_margin;
        if (cfg.no_return_is_drop && !border && !band && s_floor > cfg.min_depth &&
          s_floor < cfg.max_depth && e_range <= cfg.no_return_range)
        {
          missing[i] = 1;
          missing_at[i] = e;
        }
        continue;
      }
      const Vec3 p = camera + s * D;
      const double h = std::hypot(p.x() - camera.x(), p.y() - camera.y());
      const double z = p.z();
      if (z < -cfg.min_drop) {
        if (cfg.reject_reflections && reflection(p)) {
          mirrored[i] = 1;
          ++r.reflection_points;
          continue;
        }
        // Seen below the floor: beyond an edge, the drop where the floor should
        // have been - unless it lies among reflections (decided after the pass).
        if (s_floor > 0.0 && e_range <= cfg.max_range) {
          seen[i] = 1;
          missing_at[i] = e;
          seen_depth[i] = valid_depth(s) ? static_cast<float>(-z) : 0.0f;
        }
        continue;
      }
      if (!valid_depth(s)) {
        continue;   // far, and not below the floor: nothing to say
      }
      if (h > cfg.max_range) {
        continue;
      }
      if (z > cfg.robot_height) {
        // Passes under it; what is lowest over its path is worth telling.
        if (std::abs(p.y()) <= need && p.x() > 0.0 && z < r.overhead) {
          r.overhead = z;
          r.overhead_x = p.x();
        }
      } else if (z > cfg.max_step) {
        pts.push_back(Point{p, kObstacle, 0.0});
      } else if (z > cfg.floor_tol) {
        pts.push_back(Point{p, kThreshold, 0.0});
      } else {
        pts.push_back(Point{p, kFloor, 0.0});
      }
    }
  }

  // Missing floor counts where it is dense (a real gap in the floor, not the
  // flicker of a dull or glossy patch) and no reflection is near (a glossy
  // floor's mirror images come with holes where the stereo matching failed).
  {
    auto integral = [&](const std::vector<uint8_t> & m) {
        std::vector<int> I(static_cast<size_t>(W + 1) * (H + 1), 0);
        for (int v = 0; v < H; ++v) {
          int row = 0;
          for (int u = 0; u < W; ++u) {
            row += m[static_cast<size_t>(v) * W + u];
            I[static_cast<size_t>(v + 1) * (W + 1) + u + 1] =
              I[static_cast<size_t>(v) * (W + 1) + u + 1] + row;
          }
        }
        return I;
      };
    const std::vector<int> im = integral(missing), ir = integral(mirrored);
    auto box = [&](const std::vector<int> & I, int u, int v, int rad, int & area) {
        const int u0 = std::max(0, u - rad), v0 = std::max(0, v - rad);
        const int u1 = std::min(W, u + rad + 1), v1 = std::min(H, v + rad + 1);
        auto at = [&](int x, int y) {return I[static_cast<size_t>(y) * (W + 1) + x];};
        area = (u1 - u0) * (v1 - v0);
        return at(u1, v1) - at(u0, v1) - at(u1, v0) + at(u0, v0);
      };
    const double dense = 0.7 / static_cast<double>(step * step);
    for (int v = 0; v < H; v += step) {
      for (int u = 0; u < W; u += step) {
        const size_t i = static_cast<size_t>(v) * W + u;
        if (!missing[i] && !seen[i]) {
          continue;
        }
        int area = 0;
        if (box(ir, u, v, cfg.reflection_guard, area) > 0) {
          ++r.reflection_points;   // part of the same mirror image
          continue;
        }
        if (missing[i] && box(im, u, v, 2, area) < dense * area) {
          continue;
        }
        pts.push_back(Point{missing_at[i], kDrop, seen[i] ? seen_depth[i] : 0.0});
      }
    }
  }

  // 2. Support: a hazard needs company in its cell (one stray depth pixel is noise).
  std::unordered_map<int64_t, Cell> cells;
  for (const Point & q : pts) {
    Cell & c = cells[key(q.p.x(), q.p.y(), cfg.cell)];
    ++c.count[q.kind];
    if (q.kind == kObstacle) {
      c.top = std::max(c.top, q.p.z());
    }
  }
  auto supported = [&](const Point & q) {
      return cells[key(q.p.x(), q.p.y(), cfg.cell)].count[q.kind] >= cfg.min_support;
    };

  std::vector<Point> kept;
  kept.reserve(pts.size());
  for (const Point & q : pts) {
    const double dist = std::hypot(q.p.x(), q.p.y());
    switch (q.kind) {
      case kFloor:
        out.floor.push_back(q.p);
        ++r.floor_points;
        break;
      case kThreshold:
        if (supported(q) && dist < r.threshold_dist) {
          r.threshold_dist = dist;
          r.threshold_height = q.p.z();
        }
        break;
      case kObstacle:
        if (supported(q)) {
          out.obstacles.push_back(q.p);
          kept.push_back(q);
          ++r.obstacle_points;
          if (dist < r.obstacle_dist) {
            r.obstacle_dist = dist;
            r.obstacle_height = cells[key(q.p.x(), q.p.y(), cfg.cell)].top;
          }
        }
        break;
      case kDrop:
        if (supported(q)) {
          out.drops.emplace_back(q.p.x(), q.p.y(), cfg.edge_mark_height);
          kept.push_back(q);
          ++r.drop_points;
          if (dist < r.drop_dist) {
            r.drop_dist = dist;
            r.drop_x = q.p.x();
            r.drop_y = q.p.y();
          }
        }
        break;
      default:
        break;
    }
  }
  // How far down it goes right beyond the nearest edge: the first level seen
  // there (its lower tenth, against noise), not the deepest anywhere in view.
  r.drop_depth = 0.0;
  if (r.drop_points > 0) {
    std::vector<double> depths;
    for (const Point & q : kept) {
      if (q.kind == kDrop && q.depth > 0.0 &&
        std::hypot(q.p.x() - r.drop_x, q.p.y() - r.drop_y) < 0.3)
      {
        depths.push_back(q.depth);
      }
    }
    if (!depths.empty()) {
      std::sort(depths.begin(), depths.end());
      r.drop_depth = depths[depths.size() / 10];
    }
    r.drop_seen = !depths.empty();
  }

  find_stairs_up(kept, cfg, r);
  if (r.stairs == Stairs::None && r.drop_points > 0) {
    find_stairs_down(kept, cfg, r);
  }

  // 3. The narrowest opening ahead, slice by slice, only where the camera sees
  // wide enough for the robot; a gap open to the edge of the view is not a
  // measured opening.
  const double tan_half = std::tan(0.5 * hfov);
  for (double x = camera.x(); x < cfg.corridor_to; x += cfg.slice) {
    const double visible = std::min(cfg.search, (x - camera.x()) * tan_half);
    if (visible < need + 0.1) {
      continue;
    }
    std::vector<double> ys;
    for (const Point & q : kept) {
      if (q.p.x() >= x && q.p.x() < x + cfg.slice && std::abs(q.p.y()) < visible) {
        ys.push_back(q.p.y());
      }
    }
    if (ys.empty()) {
      continue;
    }
    std::sort(ys.begin(), ys.end());
    // Room enough beside everything it sees here: a way round, no opening to measure.
    if (std::max(ys.front() + visible, visible - ys.back()) >= 2.0 * need) {
      continue;
    }
    // Otherwise the way on is a gap between obstacles; a gap under 20 cm is
    // the spacing of points on one surface (a wall ahead), not an opening.
    double widest = 0.0;
    for (size_t i = 1; i < ys.size(); ++i) {
      widest = std::max(widest, ys[i] - ys[i - 1]);
    }
    if (widest < 0.2) {
      continue;
    }
    if (widest < r.opening) {
      r.opening = widest;
      r.opening_x = x + 0.5 * cfg.slice;
    }
  }
  r.opening_fits = r.opening >= 2.0 * need;
  return out;
}

}  // namespace rover_depth
