#include "rover_traverse/unwedge.hpp"

#include <algorithm>
#include <cmath>

namespace rover_traverse
{

namespace
{

constexpr double kFar = 1e9;

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

double segment_distance(double px, double py, const Point & a, const Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double n = dx * dx + dy * dy;
  const double t = n == 0.0 ? 0.0 : std::clamp(((px - a.x) * dx + (py - a.y) * dy) / n, 0.0, 1.0);
  return std::hypot(px - a.x - t * dx, py - a.y - t * dy);
}

bool inside(const std::vector<Point> & poly, double px, double py)
{
  bool in = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Point & a = poly[i];
    const Point & b = poly[j];
    if ((a.y > py) != (b.y > py) && px < (b.x - a.x) * (py - a.y) / (b.y - a.y) + a.x) {
      in = !in;
    }
  }
  return in;
}

double reach(const std::vector<Point> & outline)
{
  double r = 0.0;
  for (const Point & p : outline) {
    r = std::max(r, std::hypot(p.x, p.y));
  }
  return r;
}

// How far a move goes, turns counted as the distance a corner 0.3 m out moves.
double length(const Move & m)
{
  return m.straight ? std::abs(m.amount) : std::abs(m.amount) * 0.3;
}

}  // namespace

double outline_clearance(const std::vector<Point> & outline, const Pose2D & pose,
                         const std::vector<Point> & obstacles, double cell)
{
  if (outline.size() < 3) {
    return kFar;
  }
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  double best = kFar;
  for (const Point & o : obstacles) {
    const double dx = o.x - pose.x;
    const double dy = o.y - pose.y;
    const double lx = c * dx + s * dy;
    const double ly = -s * dx + c * dy;
    double d = kFar;
    for (std::size_t i = 0; i < outline.size(); ++i) {
      d = std::min(d, segment_distance(lx, ly, outline[i], outline[(i + 1) % outline.size()]));
    }
    best = std::min(best, inside(outline, lx, ly) ? -d : d);
  }
  return best >= kFar ? kFar : best - 0.5 * cell;
}

double turn_room(const std::vector<Point> & outline, double x, double y,
                 const std::vector<Point> & obstacles, double cell)
{
  double nearest = kFar;
  for (const Point & o : obstacles) {
    nearest = std::min(nearest, std::hypot(o.x - x, o.y - y));
  }
  return nearest >= kFar ? kFar : nearest - 0.5 * cell - reach(outline);
}

Pose2D after(const Pose2D & pose, const Move & move)
{
  if (move.straight) {
    return {pose.x + move.amount * std::cos(pose.yaw), pose.y + move.amount * std::sin(pose.yaw),
            pose.yaw};
  }
  return {pose.x, pose.y, wrap(pose.yaw + move.amount)};
}

std::optional<Move> choose_move(const std::vector<Point> & outline, const Pose2D & pose,
                                const std::vector<Point> & obstacles, const UnwedgeConfig & cfg)
{
  if (outline.size() < 3 || turn_room(outline, pose.x, pose.y, obstacles, cfg.cell) >= cfg.margin) {
    return std::nullopt;   // free to turn already
  }
  const double c0 = outline_clearance(outline, pose, obstacles, cfg.cell);
  // Never nearer to anything than now (or than the margin, from farther).
  const double floor = std::min(c0, cfg.margin) - 0.005;
  auto feasible = [&](const Move & m) {
      const int n = std::max(1, static_cast<int>(std::ceil(length(m) / cfg.sample)));
      for (int k = 1; k <= n; ++k) {
        Move part = m;
        part.amount = m.amount * k / n;
        if (outline_clearance(outline, after(pose, part), obstacles, cfg.cell) < floor) {
          return false;
        }
      }
      return true;
    };

  // Straight moves, shortest first, ahead before back (the camera sees ahead);
  // one that is blocked blocks every longer one that way.
  const int steps = std::max(1, static_cast<int>(std::lround(cfg.max_dist / cfg.dist_step)));
  std::vector<Move> straight;
  bool open[2] = {true, true};
  for (int i = 1; i <= steps; ++i) {
    for (int way = 0; way < 2; ++way) {
      if (!open[way]) {
        continue;
      }
      Move m{true, (way == 0 ? 1.0 : -1.0) * i * cfg.dist_step, 0.0};
      if (!feasible(m)) {
        open[way] = false;
        continue;
      }
      const Pose2D end = after(pose, m);
      m.room = turn_room(outline, end.x, end.y, obstacles, cfg.cell);
      if (m.room >= cfg.margin) {
        return m;           // the nearest place it can turn round
      }
      m.room = outline_clearance(outline, end, obstacles, cfg.cell);
      straight.push_back(m);
    }
  }

  // Nowhere to turn round within reach: the move that leaves the most room.
  std::vector<Move> moves = straight;
  const int turns = std::max(1, static_cast<int>(std::lround(cfg.max_turn / cfg.turn_step)));
  bool turn_open[2] = {true, true};
  for (int i = 1; i <= turns; ++i) {
    for (int way = 0; way < 2; ++way) {
      if (!turn_open[way]) {
        continue;
      }
      Move m{false, (way == 0 ? 1.0 : -1.0) * i * cfg.turn_step, 0.0};
      if (!feasible(m)) {
        turn_open[way] = false;
        continue;
      }
      m.room = outline_clearance(outline, after(pose, m), obstacles, cfg.cell);
      moves.push_back(m);
    }
  }
  std::optional<Move> best;
  for (const Move & m : moves) {
    if (!best || m.room > best->room + 1e-3 ||
      (m.room > best->room - 1e-3 && length(m) < length(*best)))
    {
      best = m;
    }
  }
  if (!best || best->room < c0 + cfg.gain) {
    return std::nullopt;
  }
  return best;
}

}  // namespace rover_traverse
