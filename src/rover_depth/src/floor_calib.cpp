#include "rover_depth/floor_calib.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace rover_depth
{

using lie::Mat3;
using lie::SE3;
using lie::Vec3;

lie::SE3 apply_correction(const SE3 & nominal, double roll, double pitch, double dz)
{
  // Rotation about the camera's centre, in the robot's frame: the camera
  // stays where it was measured, only its orientation and height change.
  SE3 T = nominal;
  T.R = lie::so3_exp(Vec3(roll, pitch, 0.0)) * nominal.R;
  T.t.z() += dz;
  return T;
}

FloorFit fit_floor(
  const std::vector<Vec3> & camera_points, const SE3 & guess, const FloorCalibConfig & cfg,
  unsigned seed)
{
  FloorFit fit;
  fit.T = guess;
  const Vec3 c = guess.t;

  // Points near the floor (as the guess sees it), in the useful range. At most
  // ~4000, evenly spread: plenty for three unknowns.
  std::vector<Vec3> cam, base;
  for (const Vec3 & p : camera_points) {
    const Vec3 q = guess * p;
    const double h = std::hypot(q.x() - c.x(), q.y() - c.y());
    if (std::abs(q.z()) < cfg.band && h >= cfg.min_range && h <= cfg.max_range) {
      cam.push_back(p);
      base.push_back(q);
    }
  }
  if (static_cast<int>(cam.size()) < cfg.min_points) {
    fit.why = "too little floor in view";
    return fit;
  }
  if (cam.size() > 4000) {
    const size_t step = cam.size() / 4000 + 1;
    std::vector<Vec3> c2, b2;
    for (size_t i = 0; i < cam.size(); i += step) {
      c2.push_back(cam[i]);
      b2.push_back(base[i]);
    }
    cam.swap(c2);
    base.swap(b2);
  }

  // RANSAC: the plane most points agree with, nearly level (a ramp of the
  // floor itself is fine; a wall is not).
  std::mt19937 rng(seed);
  std::uniform_int_distribution<size_t> pick(0, base.size() - 1);
  const double min_nz = std::cos(cfg.max_angle + 0.05);
  size_t best_count = 0;
  Vec3 best_n(0, 0, 1);
  Vec3 best_a = Vec3::Zero();
  for (int k = 0; k < cfg.ransac_trials; ++k) {
    const Vec3 & a = base[pick(rng)];
    const Vec3 & b = base[pick(rng)];
    const Vec3 & d = base[pick(rng)];
    Vec3 n = (b - a).cross(d - a);
    const double len = n.norm();
    if (len < 1e-6) {
      continue;
    }
    n /= len;
    if (n.z() < 0.0) {
      n = -n;
    }
    if (n.z() < min_nz) {
      continue;
    }
    size_t count = 0;
    for (const Vec3 & q : base) {
      if (std::abs(n.dot(q - a)) < cfg.inlier) {
        ++count;
      }
    }
    if (count > best_count) {
      best_count = count;
      best_n = n;
      best_a = a;
    }
  }
  std::vector<Vec3> floor_cam;
  for (size_t i = 0; i < base.size(); ++i) {
    if (std::abs(best_n.dot(base[i] - best_a)) < cfg.inlier) {
      floor_cam.push_back(cam[i]);
    }
  }
  if (static_cast<int>(floor_cam.size()) < cfg.min_points) {
    fit.why = "no level floor among the points";
    return fit;
  }

  // Gauss-Newton on SO(3) x R. Residual: a floor point's height, z = e_z . (R p + t).
  // With R <- exp(w^) R about the camera, d z / d w = (d_y, -d_x, 0) where
  // d = R p is the point relative to the camera; d z / d dz = 1.
  Mat3 R = guess.R;
  double tz = guess.t.z();
  for (int it = 0; it < cfg.iterations; ++it) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (const Vec3 & p : floor_cam) {
      const Vec3 d = R * p;
      const double r = d.z() + tz;
      const double w = std::abs(r) <= cfg.huber ? 1.0 : cfg.huber / std::abs(r);
      const Eigen::Vector3d J(d.y(), -d.x(), 1.0);
      H += w * J * J.transpose();
      g += w * J * r;
    }
    const Eigen::Vector3d step = -H.ldlt().solve(g);
    if (!step.allFinite()) {
      fit.why = "the floor does not fix the camera's pose";
      return fit;
    }
    R = lie::so3_exp(Vec3(step(0), step(1), 0.0)) * R;
    tz += step(2);
    if (step.norm() < 1e-8) {
      break;
    }
  }

  double ss = 0.0;
  int n = 0;
  for (const Vec3 & p : floor_cam) {
    const double r = (R * p).z() + tz;
    if (std::abs(r) < 3.0 * cfg.inlier) {
      ss += r * r;
      ++n;
    }
  }
  fit.inliers = n;
  fit.rms = n > 0 ? std::sqrt(ss / n) : 0.0;
  fit.T = SE3{R, Vec3(guess.t.x(), guess.t.y(), tz)};
  // The correction, as a rotation in the robot's frame and a height.
  const Vec3 w = lie::so3_log(R * guess.R.transpose());
  fit.roll = w.x();
  fit.pitch = w.y();
  fit.dz = tz - guess.t.z();
  if (n < cfg.min_points) {
    fit.why = "too few floor points fit";
  } else if (fit.rms > cfg.max_rms) {
    fit.why = "the floor is not flat enough to measure the camera";
  } else if (std::hypot(fit.roll, fit.pitch) > cfg.max_angle) {
    fit.why = "the camera seems tilted too far: check its mount";
  } else if (std::abs(fit.dz) > cfg.max_height) {
    fit.why = "the camera seems at a wrong height: check its mount";
  } else {
    fit.ok = true;
  }
  return fit;
}

}  // namespace rover_depth
