// A tiny depth camera for tests: a pinhole camera casting a ray per pixel into
// a scene of boxes, as a RealSense would see it (only what is in its line of
// sight, so a stair's tread hidden behind its nosing stays hidden).
#pragma once

#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "rover_depth/lie.hpp"
#include "rover_depth/terrain.hpp"

namespace scene
{

using rover_depth::lie::Mat3;
using rover_depth::lie::SE3;
using rover_depth::lie::Vec3;
using rover_depth::lie::so3_exp;

struct Box
{
  Vec3 lo, hi;
};

// The floor (its surface at z = 0) up to x_end.
inline Box floor_until(double x_end) {return Box{Vec3(-5, -5, -0.2), Vec3(x_end, 5, 0)};}

// The optical frame (z ahead, x right, y down) in the robot's frame.
inline Mat3 optical_to_base()
{
  Mat3 R;
  R << 0, 0, 1,
    -1, 0, 0,
    0, -1, 0;
  return R;
}

// The camera at (x, y, z), pitched down by `pitch` and rolled by `roll` (rad).
inline SE3 camera_pose(double x, double y, double z, double pitch, double roll)
{
  SE3 T;
  T.R = so3_exp(Vec3(0, pitch, 0)) * so3_exp(Vec3(roll, 0, 0)) * optical_to_base();
  T.t = Vec3(x, y, z);
  return T;
}

// Where a ray o + s d first enters a box (s > 0), or infinity.
inline double hit(const Box & b, const Vec3 & o, const Vec3 & d)
{
  double s0 = 0.0, s1 = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 3; ++i) {
    if (std::abs(d[i]) < 1e-12) {
      if (o[i] < b.lo[i] || o[i] > b.hi[i]) {
        return std::numeric_limits<double>::infinity();
      }
      continue;
    }
    double a = (b.lo[i] - o[i]) / d[i], c = (b.hi[i] - o[i]) / d[i];
    if (a > c) {
      std::swap(a, c);
    }
    s0 = std::max(s0, a);
    s1 = std::min(s1, c);
    if (s0 > s1) {
      return std::numeric_limits<double>::infinity();
    }
  }
  return s0 > 1e-9 ? s0 : std::numeric_limits<double>::infinity();
}

struct Camera
{
  SE3 pose;                 // base <- optical
  int width = 212, height = 120;
  double f = 106.0;         // pixels: ~90 x 59 deg, a decimated D435 depth image
  double max_range = 5.0;   // m along the ray
  double noise = 0.0;       // m, depth (z) noise, standard deviation
  // A glossy floor: beyond this (horizontally from the camera) the floor is a
  // mirror, and the camera sees what it reflects, below the floor; a share of
  // those pixels gets no return at all (the stereo match fails). 0: matte.
  double mirror_from = 0.0;
  double mirror_dropout = 0.0;
  bool stereo_band = false;  // a D435's left band: no return there (50 mm baseline)
};

inline double hfov(const Camera & c) {return 2.0 * std::atan(0.5 * c.width / c.f);}

// The depth image the camera takes: z-depth per pixel, 0 where nothing
// comes back (nothing hit within range, or nearer than a D435 can see).
inline rover_depth::DepthImage render_image(
  const std::vector<Box> & boxes, const Camera & cam, unsigned seed = 1)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, cam.noise > 0.0 ? cam.noise : 1.0);
  rover_depth::DepthImage img;
  img.width = cam.width;
  img.height = cam.height;
  img.fx = img.fy = cam.f;
  img.cx = 0.5 * (cam.width - 1);
  img.cy = 0.5 * (cam.height - 1);
  img.depth.assign(static_cast<size_t>(cam.width) * cam.height, 0.0f);
  for (int v = 0; v < cam.height; ++v) {
    for (int u = 0; u < cam.width; ++u) {
      const Vec3 ray((u - img.cx) / cam.f, (v - img.cy) / cam.f, 1.0);   // z = 1: s is the depth
      const Vec3 d = cam.pose.R * ray;
      double s = std::numeric_limits<double>::infinity();
      for (const Box & b : boxes) {
        s = std::min(s, hit(b, cam.pose.t, d));
      }
      if (!std::isfinite(s)) {
        continue;
      }
      const Vec3 P = cam.pose.t + s * d;
      if (cam.mirror_from > 0.0 && std::abs(P.z()) < 1e-6 &&
        std::hypot(P.x() - cam.pose.t.x(), P.y() - cam.pose.t.y()) > cam.mirror_from)
      {
        // The floor mirrors: the camera sees the reflected surface, as far below as it is above.
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        if (unit(rng) < cam.mirror_dropout) {
          continue;
        }
        const Vec3 d2(d.x(), d.y(), -d.z());
        double s2 = std::numeric_limits<double>::infinity();
        for (const Box & b : boxes) {
          s2 = std::min(s2, hit(b, P + 1e-6 * d2, d2));
        }
        if (!std::isfinite(s2)) {
          continue;
        }
        const Vec3 Q = P + s2 * d2;
        s = (cam.pose.inverse() * Vec3(Q.x(), Q.y(), -Q.z())).z();
      }
      if (s * ray.norm() > cam.max_range || s < 0.28) {
        continue;
      }
      if (cam.stereo_band && u < cam.f * 0.05 / s + 1.0) {
        continue;
      }
      if (cam.noise > 0.0) {
        s += noise(rng);
      }
      img.depth[static_cast<size_t>(v) * cam.width + u] = static_cast<float>(s);
    }
  }
  return img;
}

// The points the camera sees, in its own (optical) frame.
inline std::vector<Vec3> render(const std::vector<Box> & boxes, const Camera & cam, unsigned seed = 1)
{
  return rover_depth::image_points(render_image(boxes, cam, seed));
}

// The same points in the robot's frame, through a pose.
inline std::vector<Vec3> to_base(const std::vector<Vec3> & pts, const SE3 & T)
{
  std::vector<Vec3> out;
  out.reserve(pts.size());
  for (const Vec3 & p : pts) {
    out.push_back(T * p);
  }
  return out;
}

}  // namespace scene
