// The collision monitor's front stop zone (FrontStop: anything within 30 cm
// of the nose stops the robot): when it should be on, and its shape for the
// command the robot is following. No ROS here.
//
// A "stop" zone stops every motion, whichever way: with something within
// 30 cm ahead the robot could then neither back away nor turn away, and Nav2's
// back-up recovery and the wheel-stall back-off would be stuck with it. The
// zone is for driving forward into something; reversing and turning on the
// spot are watched by the "approach" zone along the robot's actual path.
//
// Its shape: the strip ahead of the nose, as wide as the robot, less what the
// robot's body cannot reach while it keeps to the arc it is commanded on. A
// diff drive turns about a point on its axle line, R = v / w to the side; every
// point of the body keeps its distance to that point, so nothing further from
// it than the body's furthest corner (plus a margin for the arc changing) can
// be hit. In a curve that cuts off the strip's outer far corner: a door post on
// the outside of a turn no longer stops the robot. Straight ahead nothing is
// cut. The disk is approximated from outside, so the zone is never smaller
// than the arc allows. The radius is rounded onto 25 % steps, always towards
// straighter (a straighter arc only ever keeps more of the strip): a curve held
// steady keeps one shape, and the collision monitor logs every new one.
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rover_depth
{

struct FrontStopRule
{
  double reverse = 0.005;   // m/s: slower than -this forward is reversing
  double turning = 0.05;    // rad/s: faster than this with no forward speed is turning on the spot

  // v, w: the command going into the collision monitor; held: someone asks
  // for the zone off (the robot docks in a bay with a fence 13 cm ahead).
  bool on(double v, double w, bool held) const
  {
    if (held) {
      return false;
    }
    if (v < -reverse) {
      return false;
    }
    if (std::abs(v) <= reverse && std::abs(w) > turning) {
      return false;
    }
    return true;
  }
};

struct Point2
{
  double x = 0.0;
  double y = 0.0;
};
using Shape = std::vector<Point2>;

// Nav2's footprint string "[[x, y], [x, y], ...]" (base_footprint, metres).
inline Shape parse_footprint(const std::string & text)
{
  std::vector<double> numbers;
  const char * s = text.c_str();
  while (*s) {
    const unsigned char c = static_cast<unsigned char>(*s);
    if (std::isdigit(c) || c == '-' || c == '+' || c == '.') {
      char * end = nullptr;
      numbers.push_back(std::strtod(s, &end));
      if (end == s) {
        throw std::invalid_argument("footprint: not a number at '" + std::string(s) + "'");
      }
      s = end;
    } else if (c == '[' || c == ']' || c == ',' || std::isspace(c)) {
      ++s;
    } else {
      throw std::invalid_argument("footprint: unexpected '" + std::string(1, *s) + "' in " +
              text);
    }
  }
  if (numbers.size() < 6 || numbers.size() % 2 != 0) {
    throw std::invalid_argument("footprint: needs at least 3 [x, y] points: " + text);
  }
  Shape shape;
  for (std::size_t i = 0; i < numbers.size(); i += 2) {
    shape.push_back({numbers[i], numbers[i + 1]});
  }
  return shape;
}

class FrontZone
{
public:
  // footprint: the robot's outline in base_footprint, whose origin is the
  // point it turns about on the spot (the middle of the drive axle);
  // length: how far the zone reaches ahead of the nose; margin: added to the
  // body's reach in a curve (the arc it follows is not exactly the one
  // commanded); straighter than max_radius: no cut at all (beyond ~2.5 m the
  // cut would be under a centimetre anyway); step: radius rounding ratio.
  FrontZone(
    Shape footprint, double length, double margin = 0.05, double max_radius = 3.0,
    double step = 1.25)
  : footprint_(std::move(footprint)), length_(length), margin_(margin), max_radius_(max_radius),
    step_(step)
  {
    if (footprint_.size() < 3) {
      throw std::invalid_argument("front zone: the footprint needs at least 3 points");
    }
    for (const Point2 & p : footprint_) {
      nose_ = std::max(nose_, p.x);
      side_ = std::max(side_, std::abs(p.y));
    }
    if (nose_ <= 0.0 || side_ <= 0.0) {
      throw std::invalid_argument("front zone: the footprint must surround base_footprint");
    }
    if (!(length_ > 0.0) || margin_ < 0.0 || !(max_radius_ > 0.0) || !(step_ > 1.0)) {
      throw std::invalid_argument("front zone: length, max_radius > 0, margin >= 0, step > 1");
    }
  }

  double nose() const {return nose_;}
  double side() const {return side_;}

  // The turning radius the zone is cut for (m, + left): the command's, rounded
  // up onto the steps. None: no cut (straight, or the zone is off anyway:
  // backing up or standing, FrontStopRule).
  std::optional<double> radius(double v, double w) const
  {
    if (!(v > 0.0) || w == 0.0 || std::abs(v / w) > max_radius_) {
      return std::nullopt;
    }
    const double stepped = std::pow(step_, std::ceil(std::log(std::abs(v / w)) / std::log(step_)));
    if (stepped > max_radius_) {
      return std::nullopt;
    }
    return std::copysign(stepped, w);
  }

  // The zone for the command (v forward m/s, w left rad/s), counterclockwise.
  Shape shape(double v, double w) const
  {
    const double far = nose_ + length_;
    const Shape strip{{nose_, -side_}, {far, -side_}, {far, side_}, {nose_, side_}};
    const std::optional<double> turn = radius(v, w);
    if (!turn) {
      return strip;
    }
    const double r = *turn;   // the turning point (0, r): left of the robot if r > 0
    double reach = 0.0;
    for (const Point2 & p : footprint_) {
      reach = std::max(reach, std::hypot(p.x, p.y - r));
    }
    reach += margin_;
    bool whole = true;
    for (const Point2 & p : strip) {
      whole = whole && std::hypot(p.x, p.y - r) <= reach;
    }
    if (whole) {
      return strip;
    }
    // Clip by a polygon around the disk (its edges touch the circle), so the
    // cut never takes more than the disk would.
    constexpr int kSides = 64;
    constexpr double kPi = 3.14159265358979323846;
    const double corner = reach / std::cos(kPi / kSides);
    Shape out = strip;
    for (int i = 0; i < kSides && !out.empty(); ++i) {
      const double a0 = 2.0 * kPi * i / kSides;
      const double a1 = 2.0 * kPi * (i + 1) / kSides;
      out = keep_left(out, {corner * std::cos(a0), r + corner * std::sin(a0)},
          {corner * std::cos(a1), r + corner * std::sin(a1)});
    }
    return without_repeats(out);
  }

private:
  // Sutherland-Hodgman, one edge: the part of `in` left of a -> b.
  static Shape keep_left(const Shape & in, const Point2 & a, const Point2 & b)
  {
    auto side = [&](const Point2 & p) {
        return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
      };
    Shape out;
    for (std::size_t i = 0; i < in.size(); ++i) {
      const Point2 & p = in[i];
      const Point2 & q = in[(i + 1) % in.size()];
      const double sp = side(p), sq = side(q);
      if (sp >= 0.0) {
        out.push_back(p);
      }
      if ((sp >= 0.0) != (sq >= 0.0)) {
        const double t = sp / (sp - sq);
        out.push_back({p.x + t * (q.x - p.x), p.y + t * (q.y - p.y)});
      }
    }
    return out;
  }

  // Points within a millimetre of the one before are one point.
  static Shape without_repeats(const Shape & in)
  {
    Shape out;
    for (const Point2 & p : in) {
      if (out.empty() || std::hypot(p.x - out.back().x, p.y - out.back().y) > 1e-3) {
        out.push_back(p);
      }
    }
    while (out.size() > 1 &&
      std::hypot(out.front().x - out.back().x, out.front().y - out.back().y) <= 1e-3)
    {
      out.pop_back();
    }
    return out;
  }

  Shape footprint_;
  double length_, margin_, max_radius_, step_;
  double nose_ = 0.0, side_ = 0.0;
};

}  // namespace rover_depth
