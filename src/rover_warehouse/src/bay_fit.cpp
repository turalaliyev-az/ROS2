#include "rover_warehouse/bay_fit.hpp"

#include <algorithm>
#include <cmath>

namespace rover_warehouse
{

namespace
{

struct Line
{
  bool ok = false;
  double mx = 0.0, my = 0.0;   // a point on it (the points' centre)
  double angle = 0.0;          // its direction
  double rms = 0.0;            // the points' scatter across it
  int n = 0;
};

// Total least squares: the direction of most spread through the centroid.
Line fit_line(const std::vector<Point2> & p)
{
  Line l;
  l.n = static_cast<int>(p.size());
  if (p.size() < 2) {
    return l;
  }
  for (const Point2 & q : p) {
    l.mx += q.x;
    l.my += q.y;
  }
  l.mx /= static_cast<double>(p.size());
  l.my /= static_cast<double>(p.size());
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (const Point2 & q : p) {
    const double dx = q.x - l.mx, dy = q.y - l.my;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
  }
  l.angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const double spread = std::sqrt((sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy);
  const double across = std::max(0.0, 0.5 * ((sxx + syy) - spread));
  l.rms = std::sqrt(across / static_cast<double>(p.size()));
  l.ok = true;
  return l;
}

// Fit, drop the points off the line (a corner of the fence caught in a
// guide's band, a person's leg), fit again, closing in on the lidar's own
// scatter (~1 cm): a first fit pulled askew by such points still keeps the
// wall's points within the wider first bands.
Line fit_robust(std::vector<Point2> p)
{
  Line l = fit_line(p);
  for (const double keep : {0.06, 0.04, 0.025, 0.025}) {
    if (!l.ok) {
      break;
    }
    const double nx = -std::sin(l.angle), ny = std::cos(l.angle);
    std::vector<Point2> inliers;
    for (const Point2 & q : p) {
      if (std::abs((q.x - l.mx) * nx + (q.y - l.my) * ny) <= keep) {
        inliers.push_back(q);
      }
    }
    if (inliers.size() < 2) {
      break;
    }
    p.swap(inliers);
    l = fit_line(p);
  }
  return l;
}

// The same line direction expressed near `reference` (a line has no sense of direction).
double near_angle(double a, double reference)
{
  while (a - reference > M_PI / 2.0) {
    a -= M_PI;
  }
  while (a - reference < -M_PI / 2.0) {
    a += M_PI;
  }
  return a;
}

// Where the centre line (point c, direction u) meets the line through f along v.
bool intersect(Point2 c, Point2 u, Point2 f, Point2 v, Point2 & out)
{
  const double det = u.x * (-v.y) - u.y * (-v.x);
  if (std::abs(det) < 1e-6) {
    return false;
  }
  const double rx = f.x - c.x, ry = f.y - c.y;
  const double s = (rx * (-v.y) - ry * (-v.x)) / det;
  out = Point2{c.x + s * u.x, c.y + s * u.y};
  return true;
}

// Where the bay really is near `expected`: for each heading within
// search_angle, the points beside the bay projected across it (1 cm bins)
// show the two guides as two peaks 2 x guide_y apart; the best pair gives the
// heading and the offset across, then the points between the guides projected
// along it show the fence. Returns the corrected expectation (in the points'
// frame) and false if no guides stand out.
bool coarse_align(const std::vector<Point2> & points, const Pose2 & expected,
  const BayGeometry & g, Pose2 & out)
{
  constexpr double bin = 0.01;
  const double reach = g.guide_y + g.search_offset + 0.05;
  const int bins = static_cast<int>(std::ceil(2.0 * reach / bin));
  const int gap = static_cast<int>(std::lround(2.0 * g.guide_y / bin));
  const Pose2 inv = inverse(expected);
  std::vector<Point2> local;
  local.reserve(points.size());
  for (const Point2 & p : points) {
    const Pose2 q = compose(inv, Pose2{p.x, p.y, 0.0});
    if (std::abs(q.y) < reach + 0.1 && q.x > g.guide_from - g.search_offset - 0.1 &&
      q.x < g.guide_to + g.search_offset + 0.1)
    {
      local.push_back(Point2{q.x, q.y});
    }
  }
  int best = 0;
  double best_angle = 0.0, best_offset = 0.0;
  std::vector<int> hist(static_cast<size_t>(bins));
  for (double a = -g.search_angle; a <= g.search_angle + 1e-9; a += 0.01) {
    std::fill(hist.begin(), hist.end(), 0);
    const double c = std::cos(a), s = std::sin(a);
    for (const Point2 & q : local) {
      // Into a frame turned by a: along x', across y'.
      const double along = c * q.x + s * q.y, across = -s * q.x + c * q.y;
      if (along < g.guide_from - g.search_offset || along > g.guide_to - 0.03 + g.search_offset) {
        continue;
      }
      const int k = static_cast<int>(std::floor((across + reach) / bin));
      if (k >= 0 && k < bins) {
        ++hist[static_cast<size_t>(k)];
      }
    }
    // Two peaks gap bins apart (each 3 bins wide: scatter, a wall's thickness).
    for (int k = 1; k + gap + 1 < bins; ++k) {
      const int right = hist[k - 1] + hist[k] + hist[k + 1];
      const int left = hist[k + gap - 1] + hist[k + gap] + hist[k + gap + 1];
      const int score = std::min(left, right);
      const double centre = (k + 0.5) * bin - reach + g.guide_y;
      if (score > best && std::abs(centre) <= g.search_offset) {
        best = score;
        best_angle = a;
        best_offset = centre;
      }
    }
  }
  if (best < g.min_points) {
    return false;
  }
  Pose2 found = compose(expected, compose(Pose2{0.0, 0.0, best_angle}, Pose2{0.0, best_offset, 0.0}));
  // The fence: the strongest peak along the bay between the guides.
  const Pose2 inv2 = inverse(found);
  const int fbins = static_cast<int>(std::ceil(2.0 * g.search_offset / bin)) + 1;
  std::vector<int> fh(static_cast<size_t>(fbins), 0);
  for (const Point2 & p : points) {
    const Pose2 q = compose(inv2, Pose2{p.x, p.y, 0.0});
    if (std::abs(q.y) < g.guide_y - 0.05) {
      const int k = static_cast<int>(std::floor((q.x - g.guide_to + g.search_offset) / bin));
      if (k >= 0 && k < fbins) {
        ++fh[static_cast<size_t>(k)];
      }
    }
  }
  int fbest = 0, fk = -1;
  for (int k = 1; k + 1 < fbins; ++k) {
    const int score = fh[k - 1] + fh[k] + fh[k + 1];
    if (score > fbest) {
      fbest = score;
      fk = k;
    }
  }
  if (fbest >= g.min_points) {
    const double shift = (fk + 0.5) * bin - g.search_offset;
    found = compose(found, Pose2{shift, 0.0, 0.0});
  }
  out = found;
  return true;
}

}  // namespace

Pose2 compose(const Pose2 & a, const Pose2 & b)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y,
    std::atan2(std::sin(a.yaw + b.yaw), std::cos(a.yaw + b.yaw))};
}

Pose2 inverse(const Pose2 & a)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  return Pose2{-c * a.x - s * a.y, s * a.x - c * a.y, -a.yaw};
}

BayFit fit_bay(const std::vector<Point2> & points, const Pose2 & expected_in,
  const BayGeometry & g)
{
  BayFit r;
  Pose2 expected = expected_in;
  if (!coarse_align(points, expected_in, g, expected)) {
    r.why = "no two walls the bay's width apart in view";
    return r;
  }
  const Pose2 inv = inverse(expected);
  std::vector<Point2> left, right, front;
  for (const Point2 & p : points) {
    const Pose2 q = compose(inv, Pose2{p.x, p.y, 0.0});   // in the expected bay frame
    const bool along = q.x > g.guide_from - g.tolerance && q.x < g.guide_to - 0.03;
    if (along && std::abs(q.y - g.guide_y) < g.tolerance) {
      left.push_back(Point2{q.x, q.y});
    } else if (along && std::abs(q.y + g.guide_y) < g.tolerance) {
      right.push_back(Point2{q.x, q.y});
    } else if (std::abs(q.x - g.guide_to) < g.tolerance && std::abs(q.y) < g.guide_y - 0.05) {
      front.push_back(Point2{q.x, q.y});
    }
  }
  r.left = static_cast<int>(left.size());
  r.right = static_cast<int>(right.size());
  r.front = static_cast<int>(front.size());
  if (r.left < g.min_points || r.right < g.min_points) {
    r.why = "the guides are not in view";
    return r;
  }
  const Line L = fit_robust(left), R = fit_robust(right);
  r.rms = std::max(L.rms, R.rms);
  if (r.rms > g.max_rms) {
    r.why = "the guides' points do not lie on lines";
    return r;
  }
  const double aL = near_angle(L.angle, 0.0), aR = near_angle(R.angle, 0.0);
  if (std::abs(aL - aR) > g.max_skew) {
    r.why = "the guides are not parallel";
    return r;
  }
  // Their offsets across the bay where the docked centre should be (x = 0).
  const double yL = L.my - L.mx * std::tan(aL);
  const double yR = R.my - R.mx * std::tan(aR);
  if (std::abs((yL - yR) - 2.0 * g.guide_y) > g.width_tolerance) {
    r.why = "the gap between the guides is not the bay's";
    return r;
  }
  const double heading = 0.5 * (aL + aR);
  const Point2 u{std::cos(heading), std::sin(heading)};
  const Point2 centre{0.0, 0.5 * (yL + yR)};
  Point2 origin = centre;
  if (r.front >= g.min_points) {
    const Line F = fit_robust(front);
    const double aF = near_angle(F.angle, heading + M_PI / 2.0);
    Point2 at_fence;
    if (F.rms <= g.max_rms &&
      intersect(centre, u, Point2{F.mx, F.my}, Point2{std::cos(aF), std::sin(aF)}, at_fence))
    {
      origin = Point2{at_fence.x - g.guide_to * u.x, at_fence.y - g.guide_to * u.y};
      r.longitudinal = true;
      r.rms = std::max(r.rms, F.rms);
    }
  }
  r.dock = compose(expected, Pose2{origin.x, origin.y, heading});
  r.ok = true;
  return r;
}

}  // namespace rover_warehouse
