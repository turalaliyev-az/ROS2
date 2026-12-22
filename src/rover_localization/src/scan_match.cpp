#include "rover_localization/scan_match.hpp"

#include <algorithm>
#include <cmath>

namespace rover_localization
{

namespace
{

// Sum of likelihoods of points already turned by the pose's yaw, shifted by (x, y).
double shifted_sum(const LikelihoodField & field, const std::vector<Point2> & turned,
                   double x, double y)
{
  double sum = 0.0;
  for (const auto & p : turned) {
    sum += field.likelihood(x + p.x, y + p.y);
  }
  return sum;
}

std::vector<Point2> turn(const std::vector<Point2> & points, double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  std::vector<Point2> out;
  out.reserve(points.size());
  for (const auto & p : points) {
    out.push_back({c * p.x - s * p.y, s * p.x + c * p.y});
  }
  return out;
}

struct Best
{
  Pose2 pose;
  double sum = -1.0;
  bool edge = false;
};

// Exhaustive search of a box of poses around `center`.
Best search(const LikelihoodField & field, const std::vector<Point2> & points,
            const Pose2 & center, double win_xy, double step_xy, double win_yaw,
            double step_yaw)
{
  const int nxy = std::max(0, static_cast<int>(std::round(win_xy / step_xy)));
  const int nyaw = std::max(0, static_cast<int>(std::round(win_yaw / step_yaw)));
  Best best;
  for (int a = -nyaw; a <= nyaw; ++a) {
    const double yaw = center.yaw + a * step_yaw;
    const std::vector<Point2> turned = turn(points, yaw);
    for (int i = -nxy; i <= nxy; ++i) {
      for (int j = -nxy; j <= nxy; ++j) {
        const double x = center.x + i * step_xy;
        const double y = center.y + j * step_xy;
        const double sum = shifted_sum(field, turned, x, y);
        if (sum > best.sum) {
          best.sum = sum;
          best.pose = {x, y, wrap(yaw)};
          best.edge = (nxy > 0 && (std::abs(i) == nxy || std::abs(j) == nxy)) ||
            (nyaw > 0 && std::abs(a) == nyaw);
        }
      }
    }
  }
  return best;
}

}  // namespace

double fit_score(const LikelihoodField & field, const std::vector<Point2> & points,
                 const Pose2 & pose)
{
  if (points.empty()) {
    return 0.0;
  }
  return shifted_sum(field, turn(points, pose.yaw), pose.x, pose.y) /
         static_cast<double>(points.size());
}

double hit_ratio(const LikelihoodField & field, const std::vector<Point2> & points,
                 const Pose2 & pose, double hit_dist, int * hits)
{
  int n = 0;
  for (const auto & p : points) {
    const Point2 w = transform(pose, p);
    if (field.distance(w.x, w.y) <= hit_dist) {
      ++n;
    }
  }
  if (hits) {
    *hits = n;
  }
  return points.empty() ? 0.0 : static_cast<double>(n) / static_cast<double>(points.size());
}

MatchResult match_scan(const LikelihoodField & field, const std::vector<Point2> & points,
                       const Pose2 & hint, const MatchConfig & cfg)
{
  MatchResult r;
  r.points = static_cast<int>(points.size());
  r.pose = hint;
  if (points.empty() || field.empty()) {
    return r;
  }
  r.hint_score = fit_score(field, points, hint);
  r.hint_hit_ratio = hit_ratio(field, points, hint, cfg.hit_dist);
  const Best coarse = search(field, points, hint, cfg.window_xy, cfg.step_xy, cfg.window_yaw,
                             cfg.step_yaw);
  const Best fine = search(field, points, coarse.pose, cfg.step_xy, cfg.fine_step_xy,
                           cfg.step_yaw, cfg.fine_step_yaw);
  r.pose = fine.pose;
  r.on_edge = coarse.edge;
  r.score = fine.sum / static_cast<double>(points.size());
  r.hit_ratio = hit_ratio(field, points, r.pose, cfg.hit_dist, &r.hits);

  // Pinned down? The fit moved a little each way, and turned, must get worse.
  double weakest = 1.0;
  if (r.score > 0.0) {
    for (int k = 0; k < 8; ++k) {
      const double a = k * M_PI / 4.0;
      const Pose2 p{r.pose.x + cfg.probe_xy * std::cos(a), r.pose.y + cfg.probe_xy * std::sin(a),
        r.pose.yaw};
      weakest = std::min(weakest, (r.score - fit_score(field, points, p)) / r.score);
    }
    for (double turn_by : {-cfg.probe_yaw, cfg.probe_yaw}) {
      const Pose2 p{r.pose.x, r.pose.y, wrap(r.pose.yaw + turn_by)};
      weakest = std::min(weakest, (r.score - fit_score(field, points, p)) / r.score);
    }
  } else {
    weakest = 0.0;
  }
  r.weakest_drop = weakest;
  r.trusted = !r.on_edge && r.hits >= cfg.min_hits && r.hit_ratio >= cfg.min_hit_ratio &&
    r.weakest_drop >= cfg.min_drop;
  return r;
}

}  // namespace rover_localization
