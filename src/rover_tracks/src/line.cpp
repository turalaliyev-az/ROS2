#include "rover_tracks/line.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace rover_tracks
{

namespace
{

Point minus(const Point & a, const Point & b) {return {a.x - b.x, a.y - b.y};}
double dot(const Point & a, const Point & b) {return a.x * b.x + a.y * b.y;}
double cross(const Point & a, const Point & b) {return a.x * b.y - a.y * b.x;}

/// Where on a-b (0..1) the nearest place to p is.
double place_on(const Point & a, const Point & b, const Point & p)
{
  const Point d = minus(b, a);
  const double n = dot(d, d);
  return n > 0.0 ? std::clamp(dot(minus(p, a), d) / n, 0.0, 1.0) : 0.0;
}

Point between(const Point & a, const Point & b, double t)
{
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

/// Beside the leg a-b, within the width of the side p is on.
bool beside(const Corridor & c, const Point & a, const Point & b, const Point & p)
{
  const Point d = minus(b, a);
  const double n = std::sqrt(dot(d, d));
  if (n <= 0.0) {
    return false;
  }
  const double t = dot(minus(p, a), d) / n;
  if (t < 0.0 || t > n) {
    return false;
  }
  const double off = cross(d, minus(p, a)) / n;
  return off >= 0.0 ? off <= c.left : -off <= c.right;
}

/// In the half circle round v on the far side of it, seen along d.
bool in_cap(const Corridor & c, const Point & v, const Point & d, const Point & p, bool beyond)
{
  const Point q = minus(p, v);
  const double t = dot(q, d);
  if (beyond ? t < 0.0 : t > 0.0) {
    return false;
  }
  return std::sqrt(dot(q, q)) <= (cross(d, q) >= 0.0 ? c.left : c.right);
}

/// In the wedge outside the corner v between two legs: on the side away from the turn.
bool in_corner(const Corridor & c, const Point & a, const Point & v, const Point & b,
               const Point & p)
{
  const Point d1 = minus(v, a), d2 = minus(b, v), q = minus(p, v);
  if (dot(q, d1) < 0.0 || dot(q, d2) > 0.0) {
    return false;
  }
  const double turn = cross(d1, d2);
  if (std::abs(turn) < 1e-9 * (std::sqrt(dot(d1, d1) * dot(d2, d2)) + 1e-12)) {
    return in_cap(c, v, d1, p, true);   // straight on (nothing left), or right back
  }
  return std::sqrt(dot(q, q)) <= (turn > 0.0 ? c.right : c.left);
}

bool at_point(const Corridor & c, std::size_t k, const Point & p)
{
  const Line & l = c.line;
  if (k == 0) {
    return in_cap(c, l[0], minus(l[1], l[0]), p, false);
  }
  if (k + 1 == l.size()) {
    return in_cap(c, l[k], minus(l[k], l[k - 1]), p, true);
  }
  return in_corner(c, l[k - 1], l[k], l[k + 1], p);
}

/// The corridor without points on top of each other: they have no direction.
Corridor clean(const Corridor & c)
{
  Corridor out{{}, c.left, c.right};
  for (const Point & p : c.line) {
    if (out.line.empty() || distance(out.line.back(), p) > 1e-6) {
      out.line.push_back(p);
    }
  }
  return out;
}

double heading(const Point & a, const Point & b) {return std::atan2(b.y - a.y, b.x - a.x);}

}  // namespace

double distance(const Point & a, const Point & b) {return std::hypot(a.x - b.x, a.y - b.y);}

double length(const Line & line)
{
  double sum = 0.0;
  for (std::size_t k = 1; k < line.size(); ++k) {
    sum += distance(line[k - 1], line[k]);
  }
  return sum;
}

Line simplified(const Line & line, double tolerance)
{
  if (line.size() < 3) {
    return line;
  }
  std::vector<char> keep(line.size(), 0);
  keep.front() = keep.back() = 1;
  std::vector<std::pair<std::size_t, std::size_t>> open{{0, line.size() - 1}};
  while (!open.empty()) {
    const auto [a, b] = open.back();
    open.pop_back();
    double far = tolerance;
    std::size_t far_k = 0;
    for (std::size_t k = a + 1; k < b; ++k) {
      const double d =
        distance(line[k], between(line[a], line[b], place_on(line[a], line[b], line[k])));
      if (d > far) {
        far = d;
        far_k = k;
      }
    }
    if (far_k != 0) {
      keep[far_k] = 1;
      open.push_back({a, far_k});
      open.push_back({far_k, b});
    }
  }
  Line out;
  for (std::size_t k = 0; k < line.size(); ++k) {
    if (keep[k]) {
      out.push_back(line[k]);
    }
  }
  return out;
}

Nearest nearest(const Line & line, const Point & p)
{
  Nearest best;
  if (line.empty()) {
    return best;
  }
  best.distance = distance(line[0], p);
  double along = 0.0;
  for (std::size_t k = 1; k < line.size(); ++k) {
    const double t = place_on(line[k - 1], line[k], p);
    const double d = distance(between(line[k - 1], line[k], t), p);
    const double leg = distance(line[k - 1], line[k]);
    if (d < best.distance) {
      best.distance = d;
      best.along = along + t * leg;
    }
    along += leg;
  }
  return best;
}

Line rest(const Line & line, double along)
{
  double todo = std::min(along, length(line) - 0.3);
  if (line.size() < 2 || todo <= 0.0) {
    return line;
  }
  for (std::size_t k = 1; k < line.size(); ++k) {
    const double leg = distance(line[k - 1], line[k]);
    if (todo < leg) {
      Line out{between(line[k - 1], line[k], todo / leg)};
      out.insert(out.end(), line.begin() + static_cast<std::ptrdiff_t>(k), line.end());
      return out;
    }
    todo -= leg;
  }
  return line;
}

double start_heading(const Line & line, double over)
{
  for (const Point & p : line) {
    if (distance(line.front(), p) >= over) {
      return heading(line.front(), p);
    }
  }
  return line.size() < 2 ? 0.0 : heading(line.front(), line.back());
}

double end_heading(const Line & line, double over)
{
  for (auto p = line.rbegin(); p != line.rend(); ++p) {
    if (distance(line.back(), *p) >= over) {
      return heading(*p, line.back());
    }
  }
  return line.size() < 2 ? 0.0 : heading(line.front(), line.back());
}

std::vector<Line> sections(const Line & line, double touch, double skip)
{
  std::vector<double> along(line.size(), 0.0);
  for (std::size_t k = 1; k < line.size(); ++k) {
    along[k] = along[k - 1] + distance(line[k - 1], line[k]);
  }
  const auto part = [&line](std::size_t a, std::size_t b) {
      return Line(line.begin() + static_cast<std::ptrdiff_t>(a),
                  line.begin() + static_cast<std::ptrdiff_t>(b) + 1);
    };
  std::vector<Line> out;
  std::size_t start = 0;
  for (std::size_t j = 1; j < line.size(); ++j) {
    std::size_t i = start;
    bool back = false;
    while (i < j && along[j] - along[i] > skip) {
      const double d = distance(line[i], line[j]);
      if (d < touch && along[j] - along[i] > d + skip) {
        back = true;
        break;
      }
      // No place nearer along the line than (d - touch) can be within touch.
      const double next = along[i] + std::max(d - touch, 0.0);
      do {
        ++i;
      } while (i < j && along[i] < next);
    }
    if (!back) {
      continue;
    }
    std::size_t far = i + 1;
    for (std::size_t k = i + 1; k <= j; ++k) {
      if (distance(line[i], line[k]) > distance(line[i], line[far])) {
        far = k;
      }
    }
    out.push_back(part(start, far));
    start = j = far;
  }
  if (start + 1 < line.size()) {
    out.push_back(part(start, line.size() - 1));
  }
  return out;
}

bool holds(const Corridor & corridor, const Point & p)
{
  const Corridor c = clean(corridor);
  if (c.line.size() < 2) {
    return !c.line.empty() && distance(c.line[0], p) <= std::min(c.left, c.right);
  }
  for (std::size_t k = 0; k < c.line.size(); ++k) {
    if ((k > 0 && beside(c, c.line[k - 1], c.line[k], p)) || at_point(c, k, p)) {
      return true;
    }
  }
  return false;
}

std::vector<float> open_cells(const Corridor & corridor, const Raster & raster)
{
  std::vector<float> out(raster.width * raster.height, CLOSED);
  std::vector<uint8_t> open(out.size(), 0);
  std::vector<float> away(out.size(), std::numeric_limits<float>::max());
  const Corridor c = clean(corridor);
  if (c.line.size() < 2 || out.empty()) {
    return out;
  }
  const double reach = std::max(c.left, c.right);
  const auto cells = [&raster](double low, double high, double origin, std::size_t n) {
      const auto at = [&](double v) {
          return std::clamp(std::floor((v - origin) / raster.resolution), 0.0,
                            static_cast<double>(n));
        };
      return std::make_pair(static_cast<std::size_t>(at(low)),
                            std::min(n, static_cast<std::size_t>(at(high)) + 1));
    };
  const auto paint = [&](const Point & a, const Point & b, const auto & inside) {
      const auto [i0, i1] = cells(std::min(a.x, b.x) - reach, std::max(a.x, b.x) + reach,
                                  raster.origin_x, raster.width);
      const auto [j0, j1] = cells(std::min(a.y, b.y) - reach, std::max(a.y, b.y) + reach,
                                  raster.origin_y, raster.height);
      for (std::size_t j = j0; j < j1; ++j) {
        for (std::size_t i = i0; i < i1; ++i) {
          const std::size_t at = j * raster.width + i;
          const Point p{raster.origin_x + (static_cast<double>(i) + 0.5) * raster.resolution,
            raster.origin_y + (static_cast<double>(j) + 0.5) * raster.resolution};
          away[at] = std::min(away[at],
                              static_cast<float>(distance(p, between(a, b, place_on(a, b, p)))));
          if (!open[at] && inside(p)) {
            open[at] = 1;
          }
        }
      }
    };
  for (std::size_t k = 0; k < c.line.size(); ++k) {
    paint(c.line[k], c.line[k], [&](const Point & p) {return at_point(c, k, p);});
    if (k > 0) {
      paint(c.line[k - 1], c.line[k],
            [&](const Point & p) {return beside(c, c.line[k - 1], c.line[k], p);});
    }
  }
  for (std::size_t k = 0; k < out.size(); ++k) {
    if (open[k]) {
      out[k] = away[k];
    }
  }
  return out;
}

}  // namespace rover_tracks
