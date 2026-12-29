// Motion guard: the last check before the wheels. No ROS here.
//
// Every command, whoever sends it (the web joystick, Nav2 through its
// collision monitor, a script), is checked against what the lidar and the
// depth camera see round the robot. The robot is moved, in thought, along the
// command until it could stand still (reaction time, then braking); a command
// is refused when on that way its outline would come closer than `margin` to
// any point and closer than that point is now. So the check is only ever
// against the way the robot is going: with something just ahead it may still
// back away, and with a corner at its side it may still turn the other way.
// Points deep inside the outline are the robot itself (its own cables, a
// wheel) and are left out.
//
// DirectionWatch tells whether the robot moves the way its wheel odometry
// says. A drive mounted the other way round than its setting says sends the
// robot backwards when forward is commanded, and every obstacle check above,
// done for the way the robot thinks it goes, then looks the wrong way
// (2026-12-18: after the robot was taken apart and put together again it ran
// into something "behind" it). Two lidar scans taken some way apart are laid
// over each other once with the odometry's move and once with the move turned
// round (the drive turned round: forward is backward, turns stay turns); when
// the turned-round move fits clearly better twice running, the drive's
// setting is wrong.
//
// A turn on the spot tells too, before the robot has gone anywhere: with the
// wheels' axle at one end of the platform, turning the platform round under
// the sensors takes the rotation centre to the other end, and the scans then
// turn about a point `axle_shift` away from the one told.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rover_depth/front_stop.hpp"   // Point2, Shape, parse_footprint

namespace rover_depth
{

enum SensorBit : std::uint8_t { kLidar = 1, kCamera = 2 };

struct GuardPoint
{
  double x = 0.0;
  double y = 0.0;
  std::uint8_t sensor = kLidar;
};

struct Pose2
{
  double x = 0.0;
  double y = 0.0;
  double th = 0.0;
};

// Where `to` is, seen from `from` (both in the same fixed frame).
inline Pose2 relative(const Pose2 & from, const Pose2 & to)
{
  const double c = std::cos(from.th), s = std::sin(from.th);
  const double dx = to.x - from.x, dy = to.y - from.y;
  return {c * dx + s * dy, -s * dx + c * dy, std::remainder(to.th - from.th, 2.0 * M_PI)};
}

// A point given in `pose`'s frame, in the frame `pose` is given in.
inline Point2 apply(const Pose2 & pose, double x, double y)
{
  const double c = std::cos(pose.th), s = std::sin(pose.th);
  return {pose.x + c * x - s * y, pose.y + s * x + c * y};
}

// Distance from (px, py) to the polygon's edge; negative inside.
inline double signed_distance(const Shape & poly, double px, double py)
{
  double best = std::numeric_limits<double>::infinity();
  bool inside = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Point2 & a = poly[j];
    const Point2 & b = poly[i];
    if ((a.y > py) != (b.y > py)) {
      const double xc = a.x + (py - a.y) * (b.x - a.x) / (b.y - a.y);
      if (px < xc) {
        inside = !inside;
      }
    }
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    double t = len2 > 0.0 ? ((px - a.x) * dx + (py - a.y) * dy) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    best = std::min(best, std::hypot(a.x + t * dx - px, a.y + t * dy - py));
  }
  return inside ? -best : best;
}

struct GuardConfig
{
  double margin = 0.05;         // m: closest the outline may come to anything
  // s: from a command to the brakes taking hold. Measured 0.19 s on the robot
  // (2026-12-16, through velocity_smoother and the hoverboard); plus up to one
  // lidar turn (0.1 s) the points are old.
  double reaction = 0.35;
  double decel = 1.0;           // m/s^2: motor_bridge's linear braking
  double turn_decel = 2.0;      // rad/s^2: its angular braking
  double step = 0.02;           // m: one step of the way, simulated
  double turn_step = 0.035;     // rad
  double inside_ignore = 0.06;  // m: points deeper inside the outline are the robot itself
  double tolerance = 0.003;     // m: a clearance that changes less than this is not changing
  double moving = 1e-3;         // m/s or rad/s: below this a command component is zero
};

struct Verdict
{
  bool ok = true;
  std::uint8_t by = 0;          // the sensors whose points refuse it
  // The smallest clearance on the way (m): of the refusing points if refused.
  double clearance = std::numeric_limits<double>::infinity();
  double x = 0.0, y = 0.0;      // that point (base_footprint)
};

class MotionGuard
{
public:
  // footprint: the robot's outline in base_footprint (origin: the middle of
  // the drive axle, the point it turns about on the spot).
  explicit MotionGuard(Shape footprint, GuardConfig cfg = {})
  : fp_(std::move(footprint)), cfg_(cfg)
  {
    if (fp_.size() < 3) {
      throw std::invalid_argument("motion guard: the footprint needs at least 3 points");
    }
    if (signed_distance(fp_, 0.0, 0.0) >= 0.0) {
      throw std::invalid_argument("motion guard: the footprint must surround base_footprint");
    }
    if (!(cfg_.margin >= 0.0) || !(cfg_.reaction >= 0.0) || !(cfg_.decel > 0.0) ||
      !(cfg_.turn_decel > 0.0) || !(cfg_.step > 0.0) || !(cfg_.turn_step > 0.0))
    {
      throw std::invalid_argument("motion guard: margin, reaction >= 0; decelerations, steps > 0");
    }
    for (const Point2 & p : fp_) {
      reach_ = std::max(reach_, std::hypot(p.x, p.y));
    }
  }

  const Shape & footprint() const {return fp_;}
  const GuardConfig & config() const {return cfg_;}

  // The poses the robot passes through, commanded (v, w) now, until it could
  // stand: base_footprint now, the last one is where it would stop.
  std::vector<Pose2> path(double v, double w) const
  {
    const double s = std::abs(v) > cfg_.moving ?
      std::abs(v) * cfg_.reaction + v * v / (2.0 * cfg_.decel) : 0.0;
    const double a = std::abs(w) > cfg_.moving ?
      std::abs(w) * cfg_.reaction + w * w / (2.0 * cfg_.turn_decel) : 0.0;
    const int n = std::clamp(
      static_cast<int>(std::ceil(std::max(s / cfg_.step, a / cfg_.turn_step))), 1, 200);
    const double ds = std::copysign(s, v) / n, da = std::copysign(a, w) / n;
    std::vector<Pose2> out;
    out.reserve(static_cast<std::size_t>(n));
    Pose2 p;
    for (int k = 0; k < n; ++k) {
      const double mid = p.th + 0.5 * da;
      p.x += ds * std::cos(mid);
      p.y += ds * std::sin(mid);
      p.th += da;
      out.push_back(p);
    }
    return out;
  }

  // Standing still is always allowed.
  Verdict check(const std::vector<GuardPoint> & points, double v, double w) const
  {
    Verdict out;
    if (std::abs(v) <= cfg_.moving && std::abs(w) <= cfg_.moving) {
      return out;
    }
    const std::vector<Pose2> poses = path(v, w);
    const Pose2 & end = poses.back();
    // Nothing further than this from the axle middle can come into reach.
    const double limit = reach_ + std::hypot(end.x, end.y) + cfg_.margin + 0.05;
    for (const GuardPoint & p : points) {
      if (std::hypot(p.x, p.y) > limit) {
        continue;
      }
      const double now = signed_distance(fp_, p.x, p.y);
      if (now < -cfg_.inside_ignore) {
        continue;
      }
      double low = now;
      for (const Pose2 & q : poses) {
        // The point as the robot would see it from q.
        const double c = std::cos(q.th), s = std::sin(q.th);
        const double dx = p.x - q.x, dy = p.y - q.y;
        low = std::min(low, signed_distance(fp_, c * dx + s * dy, -s * dx + c * dy));
      }
      if (low < cfg_.margin && low < now - cfg_.tolerance) {
        out.by |= p.sensor;
        if (out.ok || low < out.clearance) {
          out.clearance = low;
          out.x = p.x;
          out.y = p.y;
        }
        out.ok = false;
      } else if (out.ok && low < out.clearance) {
        out.clearance = low;
        out.x = p.x;
        out.y = p.y;
      }
    }
    return out;
  }

  // The nearest point to the outline: clearance (negative inside), where, which sensor.
  // Points deeper inside than inside_ignore are the robot itself and do not count.
  Verdict nearest(const std::vector<GuardPoint> & points) const
  {
    Verdict out;
    for (const GuardPoint & p : points) {
      const double d = signed_distance(fp_, p.x, p.y);
      if (d < -cfg_.inside_ignore || d >= out.clearance) {
        continue;
      }
      out.clearance = d;
      out.x = p.x;
      out.y = p.y;
      out.by = p.sensor;
    }
    return out;
  }

private:
  Shape fp_;
  GuardConfig cfg_;
  double reach_ = 0.0;
};

// What to pass on for a command: it as it is, else only its turn (the robot
// may turn away from what is ahead), else nothing.
struct Decision
{
  double v = 0.0, w = 0.0;
  Verdict verdict;   // of the command as sent
  bool trimmed = false;   // passed on as a turn on the spot
};

inline Decision decide(
  const MotionGuard & guard, const std::vector<GuardPoint> & points, double v, double w,
  bool forward_blind = false)
{
  Decision d;
  const double moving = guard.config().moving;
  d.verdict = guard.check(points, v, w);
  // Driving forward with the camera out: low things ahead are not seen.
  const bool blind = forward_blind && v > moving;
  if (d.verdict.ok && !blind) {
    d.v = v;
    d.w = w;
    return d;
  }
  if (std::abs(w) > moving && (std::abs(v) > moving) && guard.check(points, 0.0, w).ok) {
    d.w = w;
    d.trimmed = true;
  }
  if (blind && d.verdict.ok) {
    d.verdict.ok = false;   // refused for the blindness, not for a point
  }
  return d;
}

// ---------------------------------------------------------------- direction

// Distances to the surfaces a scan saw, on a grid of cells. The points come in
// the scan's order: between neighbours close together the surface goes on, and
// is filled in. (Taken as bare points, 5-15 cm apart a few metres away, a
// perfect fit is still centimetres off, and small moves cannot be told.)
class ScanGrid
{
public:
  explicit ScanGrid(const std::vector<Point2> & points, double cell = 0.1, double join = 0.3)
  : cell_(cell)
  {
    for (std::size_t i = 0; i < points.size(); ++i) {
      const Point2 & p = points[i];
      add(p);
      const Point2 & q = points[(i + 1) % points.size()];
      const double gap = std::hypot(q.x - p.x, q.y - p.y);
      if (gap <= join) {
        const int n = static_cast<int>(gap / 0.02);
        for (int k = 1; k <= n; ++k) {
          const double part = static_cast<double>(k) / (n + 1);
          add({p.x + part * (q.x - p.x), p.y + part * (q.y - p.y)});
        }
      }
    }
  }

  // Distance to the nearest point, at most `cap`.
  double distance(double x, double y, double cap) const
  {
    const long cx = cell_index(x), cy = cell_index(y);
    const long r = static_cast<long>(std::ceil(cap / cell_));
    double best = cap;
    for (long i = cx - r; i <= cx + r; ++i) {
      for (long j = cy - r; j <= cy + r; ++j) {
        const auto it = cells_.find(key(i, j));
        if (it == cells_.end()) {
          continue;
        }
        for (const Point2 & p : it->second) {
          best = std::min(best, std::hypot(p.x - x, p.y - y));
        }
      }
    }
    return best;
  }

private:
  void add(const Point2 & p) {cells_[key(cell_index(p.x), cell_index(p.y))].push_back(p);}
  long cell_index(double v) const {return static_cast<long>(std::floor(v / cell_));}
  static long long key(long i, long j) {return (static_cast<long long>(i) << 32) ^ (j & 0xffffffffLL);}

  double cell_;
  std::unordered_map<long long, std::vector<Point2>> cells_;
};

// Mean distance of `cur`'s points, moved by `move` (cur's pose seen from
// ref's) into ref's frame, to ref's nearest points; each at most `cap`, so a
// person walking by or a surface come into view counts, but only so much. (A
// median would not do: with the walls along the way most points slide along
// them and fit a wrong move nearly as well as the right one.)
inline double scan_fit(
  const ScanGrid & ref, const std::vector<Point2> & cur, const Pose2 & move, double cap = 0.3)
{
  if (cur.empty()) {
    return cap;
  }
  double sum = 0.0;
  for (const Point2 & p : cur) {
    const Point2 q = apply(move, p.x, p.y);
    sum += ref.distance(q.x, q.y, cap);
  }
  return sum / static_cast<double>(cur.size());
}

struct DirectionConfig
{
  double min_move = 0.08;   // m driven between the two scans compared; when they cannot
  double more = 0.04;       // tell, again each time it has gone this much further
  double max_turn = 0.6;    // rad: more turning between them and they are not compared,
  double max_move = 0.8;    // m: nor more driving
  double max_age = 5.0;     // s: a reference scan older than this while standing is renewed
  // The right move's fit (m) must be better than `fits`, better than `ratio`
  // times the other's, and better by `gap`: lidar noise alone (~1 cm) never
  // decides it.
  double fits = 0.06;
  double ratio = 0.5;
  double gap = 0.03;
  int confirm = 2;          // comparisons running that must say "turned round"
  std::size_t min_points = 100;
  double range = 12.0;      // m: points further than this are left out
  // m, along x: from the rotation centre as told to where it is when the
  // platform is turned round under the sensors. 0: the same place (or not
  // known), and turns say nothing.
  double axle_shift = 0.0;
  double min_shift = 0.12;  // m the two centres' moves must differ by for a turn to tell,
                            // and `more` further when it cannot
  // rad: how far the odometry's turn may be off (its scan and pose are not
  // from the very same moment); tried only where the robot turned.
  double turn_slack = 0.06;
};

class DirectionWatch
{
public:
  enum class State { kUnknown, kOk, kReversed };

  explicit DirectionWatch(DirectionConfig cfg = {})
  : cfg_(cfg) {}

  // One lidar scan (base_footprint) with the wheel odometry's pose at it;
  // t in seconds. Returns the direction's state after it.
  State feed(const std::vector<Point2> & scan, const Pose2 & odom, double t)
  {
    std::vector<Point2> pts;
    pts.reserve(scan.size());
    for (const Point2 & p : scan) {
      if (std::hypot(p.x, p.y) <= cfg_.range) {
        pts.push_back(p);
      }
    }
    if (pts.size() < cfg_.min_points) {
      return motion_.state;
    }
    // Each question keeps its own earlier scan: in a curve the robot has gone
    // far enough for the one long before it has turned enough for the other.
    look(motion_, pts, odom, t);
    if (cfg_.axle_shift != 0.0) {
      look(axle_, pts, odom, t);
    }
    return motion_.state;
  }

  // Forget everything (the drive's setting changed, the operator cleared it).
  void reset()
  {
    motion_ = axle_ = Belief{};
  }

  State state() const {return motion_.state;}
  // kReversed: the wheels' axle is at the platform's other end.
  State axle() const {return axle_.state;}
  // Not built as told, one way or the other: nothing may drive.
  bool wrong() const
  {
    return motion_.state == State::kReversed || axle_.state == State::kReversed;
  }
  // The last comparison: median fit of the odometry's move and of it turned round (m).
  std::pair<double, double> last_fit() const {return {last_as_told_, last_turned_};}

private:
  struct Belief
  {
    State state = State::kUnknown;
    int turned_run = 0;
    std::vector<Point2> ref;   // the earlier scan it is asked with, and its pose
    Pose2 ref_odom;
    double ref_t = 0.0;
    double next = 0.0;         // m: compared (again) from here on
  };

  void look(Belief & b, const std::vector<Point2> & pts, const Pose2 & odom, double t)
  {
    const bool of_axle = &b == &axle_;
    const Pose2 move = relative(b.ref_odom, odom);
    const double moved = std::hypot(move.x, move.y);
    // What a turn adds to the told centre's move when the real one is `axle_shift` ahead.
    const Point2 swing{cfg_.axle_shift * (1.0 - std::cos(move.th)),
      -cfg_.axle_shift * std::sin(move.th)};
    if (!b.ref.empty() && std::abs(move.th) <= cfg_.max_turn && moved <= cfg_.max_move) {
      const double apart = of_axle ? std::hypot(swing.x, swing.y) : moved;
      if (apart < b.next) {
        if (moved >= 0.02 || t - b.ref_t <= cfg_.max_age) {
          return;   // not enough to tell yet
        }           // else (nearly) standing: keep the reference fresh
      } else {
        // Every way it can be: the motors as told or turned round, the axle
        // where told or at the platform's other end.
        const ScanGrid grid(b.ref);
        double fit[2][2];
        for (int m = 0; m < 2; ++m) {
          for (int a = 0; a < 2; ++a) {
            const double sign = m ? -1.0 : 1.0;
            fit[m][a] = a && cfg_.axle_shift == 0.0 ? fit[m][0] :
              best_fit(grid, pts, Pose2{sign * move.x + (a ? swing.x : 0.0),
                  sign * move.y + (a ? swing.y : 0.0), move.th});
          }
        }
        bool told;
        if (of_axle) {
          told = vote(b, std::min(fit[0][0], fit[1][0]), std::min(fit[0][1], fit[1][1]));
        } else {
          last_as_told_ = std::min(fit[0][0], fit[0][1]);
          last_turned_ = std::min(fit[1][0], fit[1][1]);
          told = vote(b, last_as_told_, last_turned_);
        }
        if (!told) {
          b.next = apart + cfg_.more;   // further apart they may
          return;
        }
      }
    }
    b.ref = pts;
    b.ref_odom = odom;
    b.ref_t = t;
    b.next = of_axle ? cfg_.min_shift : cfg_.min_move;
  }

  bool better(double a, double b) const
  {
    return a <= cfg_.fits && a < cfg_.ratio * b && b - a > cfg_.gap;
  }

  // False: the scans cannot tell (a long bare corridor, wheels slipping, a lifted robot).
  bool vote(Belief & v, double as_told, double turned) const
  {
    if (better(turned, as_told)) {
      if (++v.turned_run >= cfg_.confirm) {
        v.state = State::kReversed;
      }
      return true;
    }
    if (better(as_told, turned)) {
      v.turned_run = 0;
      if (v.state != State::kReversed) {
        v.state = State::kOk;
      }
      return true;
    }
    return false;
  }

  double best_fit(const ScanGrid & grid, const std::vector<Point2> & pts, const Pose2 & move) const
  {
    double best = scan_fit(grid, pts, move);
    if (std::abs(move.th) <= cfg_.turn_slack) {
      return best;
    }
    // Coarse steps first, then finer ones round the best: a few metres away
    // a hundredth of a radian is already centimetres.
    double at = 0.0;
    auto look_at = [&](double d) {
        const double fit = scan_fit(grid, pts, Pose2{move.x, move.y, move.th + d});
        if (fit < best) {
          best = fit;
          at = d;
        }
      };
    double step = cfg_.turn_slack / 3.0;
    for (int k = 1; k <= 3; ++k) {
      look_at(k * step);
      look_at(-k * step);
    }
    for (int k = 0; k < 2; ++k) {
      step /= 2.0;
      const double middle = at;
      look_at(middle + step);
      look_at(middle - step);
    }
    return best;
  }

  DirectionConfig cfg_;
  Belief motion_, axle_;
  double last_as_told_ = NAN, last_turned_ = NAN;
};

}  // namespace rover_depth
