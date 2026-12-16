#include <gtest/gtest.h>

#include <random>

#include "rover_depth/lie.hpp"

using namespace rover_depth::lie;

namespace
{
Vec3 random_vec(std::mt19937 & rng, double scale)
{
  std::uniform_real_distribution<double> u(-scale, scale);
  return Vec3(u(rng), u(rng), u(rng));
}
}  // namespace

TEST(Lie, So3ExpIsARotationAndLogUndoesIt)
{
  std::mt19937 rng(3);
  for (double scale : {1e-7, 1e-3, 0.5, 1.5}) {
    for (int k = 0; k < 50; ++k) {
      const Vec3 w = random_vec(rng, scale);
      const Mat3 R = so3_exp(w);
      EXPECT_NEAR((R.transpose() * R - Mat3::Identity()).norm(), 0.0, 1e-12);
      EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
      EXPECT_NEAR((so3_log(R) - w).norm(), 0.0, 1e-9) << "scale " << scale;
    }
  }
}

TEST(Lie, So3LogNearHalfATurn)
{
  for (const Vec3 & axis : {Vec3(1, 0, 0), Vec3(0, 1, 1).normalized(), Vec3(1, -2, 3).normalized()}) {
    const Vec3 w = (M_PI - 1e-6) * axis;
    EXPECT_NEAR((so3_exp(so3_log(so3_exp(w))) - so3_exp(w)).norm(), 0.0, 1e-6);
  }
}

TEST(Lie, LeftJacobianMatchesTheExponentialsDerivative)
{
  // exp(w + dw) ~ exp(J_l(w) dw) exp(w) for a small dw.
  std::mt19937 rng(5);
  for (int k = 0; k < 20; ++k) {
    const Vec3 w = random_vec(rng, 1.2), dw = random_vec(rng, 1e-6);
    const Mat3 lhs = so3_exp(w + dw);
    const Mat3 rhs = so3_exp(so3_left_jacobian(w) * dw) * so3_exp(w);
    EXPECT_NEAR((lhs - rhs).norm(), 0.0, 1e-11);
    EXPECT_NEAR((so3_left_jacobian(w) * so3_left_jacobian_inverse(w) - Mat3::Identity()).norm(),
      0.0, 1e-9);
  }
}

TEST(Lie, Se3ExpLogAndAdjoint)
{
  std::mt19937 rng(7);
  for (int k = 0; k < 50; ++k) {
    Vec6 xi;
    xi.head<3>() = random_vec(rng, 2.0);
    xi.tail<3>() = random_vec(rng, 1.0);
    const SE3 T = se3_exp(xi);
    EXPECT_NEAR((se3_log(T) - xi).norm(), 0.0, 1e-9);
    // T exp(eta) T^-1 = exp(Ad(T) eta)
    Vec6 eta;
    eta.head<3>() = random_vec(rng, 0.3);
    eta.tail<3>() = random_vec(rng, 0.3);
    const SE3 a = T * se3_exp(eta) * T.inverse();
    const SE3 b = se3_exp(adjoint(T) * eta);
    EXPECT_NEAR((a.R - b.R).norm(), 0.0, 1e-9);
    EXPECT_NEAR((a.t - b.t).norm(), 0.0, 1e-9);
  }
}
