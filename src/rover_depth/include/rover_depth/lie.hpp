// Lie groups for rigid motion: SO(3) (rotations) and SE(3) (rotation and
// translation), with their Lie algebras so(3) and se(3) - the tangent spaces
// where a small change of a pose is a plain 3- or 6-vector.
//
// Why: a camera's pose is not a vector. Optimising roll/pitch as Euler angles
// has singularities and order dependence; instead every step of an estimate
// is a vector w in the algebra, applied on the group with the exponential
// map: R <- exp(w^) R. Averages and filters work in the algebra too (log map),
// which is exact on the manifold, not an approximation of angles.
//
// Conventions: hat(w) is the skew matrix with hat(w) v = w x v; an se(3)
// vector is xi = (rho, phi): translation part first, rotation second;
// perturbations are on the left (in the parent frame).
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace rover_depth::lie
{

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat6 = Eigen::Matrix<double, 6, 6>;

inline Mat3 hat(const Vec3 & w)
{
  Mat3 m;
  m << 0.0, -w.z(), w.y(),
    w.z(), 0.0, -w.x(),
    -w.y(), w.x(), 0.0;
  return m;
}

inline Vec3 vee(const Mat3 & m) {return Vec3(m(2, 1), m(0, 2), m(1, 0));}

// exp: so(3) -> SO(3), Rodrigues' formula (series near zero).
inline Mat3 so3_exp(const Vec3 & w)
{
  const double th2 = w.squaredNorm();
  const double th = std::sqrt(th2);
  double a, b;   // sin(th)/th, (1 - cos(th))/th^2
  if (th < 1e-5) {
    a = 1.0 - th2 / 6.0;
    b = 0.5 - th2 / 24.0;
  } else {
    a = std::sin(th) / th;
    b = (1.0 - std::cos(th)) / th2;
  }
  const Mat3 W = hat(w);
  return Mat3::Identity() + a * W + b * W * W;
}

// log: SO(3) -> so(3), the rotation vector (angle up to pi).
inline Vec3 so3_log(const Mat3 & R)
{
  const double c = std::clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0);
  const double th = std::acos(c);
  if (th < 1e-5) {
    return 0.5 * (1.0 + th * th / 6.0) * vee(R - R.transpose());
  }
  if (M_PI - th < 1e-4) {
    // Near pi sin(th) -> 0: the axis from the symmetric part alone,
    // (R + R^T) / 2 = cos(th) I + (1 - cos(th)) a a^T.
    const Mat3 S = (0.5 * (R + R.transpose()) - c * Mat3::Identity()) / (1.0 - c);
    Eigen::Index k = 0;
    S.diagonal().maxCoeff(&k);
    Vec3 axis = S.col(k) / std::sqrt(std::max(S(k, k), 1e-12));
    axis.normalize();
    // The sign that agrees with the (small) antisymmetric part.
    if (axis.dot(vee(R - R.transpose())) < 0.0) {
      axis = -axis;
    }
    return th * axis;
  }
  return th / (2.0 * std::sin(th)) * vee(R - R.transpose());
}

// Left Jacobian of SO(3): d exp(w) maps algebra steps to group steps.
inline Mat3 so3_left_jacobian(const Vec3 & w)
{
  const double th2 = w.squaredNorm();
  const double th = std::sqrt(th2);
  const Mat3 W = hat(w);
  if (th < 1e-5) {
    return Mat3::Identity() + 0.5 * W + W * W / 6.0;
  }
  return Mat3::Identity() + (1.0 - std::cos(th)) / th2 * W +
         (th - std::sin(th)) / (th2 * th) * W * W;
}

inline Mat3 so3_left_jacobian_inverse(const Vec3 & w)
{
  const double th2 = w.squaredNorm();
  const double th = std::sqrt(th2);
  const Mat3 W = hat(w);
  if (th < 1e-5) {
    return Mat3::Identity() - 0.5 * W + W * W / 12.0;
  }
  const double k = 1.0 / th2 - (1.0 + std::cos(th)) / (2.0 * th * std::sin(th));
  return Mat3::Identity() - 0.5 * W + k * W * W;
}

struct SE3
{
  Mat3 R = Mat3::Identity();
  Vec3 t = Vec3::Zero();

  Vec3 operator*(const Vec3 & p) const {return R * p + t;}
  SE3 operator*(const SE3 & o) const {return SE3{R * o.R, R * o.t + t};}
  SE3 inverse() const {return SE3{R.transpose(), -(R.transpose() * t)};}
};

// exp: se(3) -> SE(3).
inline SE3 se3_exp(const Vec6 & xi)
{
  const Vec3 rho = xi.head<3>(), phi = xi.tail<3>();
  return SE3{so3_exp(phi), so3_left_jacobian(phi) * rho};
}

// log: SE(3) -> se(3).
inline Vec6 se3_log(const SE3 & T)
{
  const Vec3 phi = so3_log(T.R);
  Vec6 xi;
  xi.head<3>() = so3_left_jacobian_inverse(phi) * T.t;
  xi.tail<3>() = phi;
  return xi;
}

// Adjoint: moves a twist from a child frame to the parent, Ad(T) xi.
inline Mat6 adjoint(const SE3 & T)
{
  Mat6 A = Mat6::Zero();
  A.topLeftCorner<3, 3>() = T.R;
  A.topRightCorner<3, 3>() = hat(T.t) * T.R;
  A.bottomRightCorner<3, 3>() = T.R;
  return A;
}

// Roll and pitch of a rotation (about x, then y, in the parent frame), for reports.
inline void roll_pitch(const Mat3 & R, double & roll, double & pitch)
{
  pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
  roll = std::atan2(R(2, 1), R(2, 2));
}

}  // namespace rover_depth::lie
