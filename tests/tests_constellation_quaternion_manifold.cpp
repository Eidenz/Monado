// Copyright 2026, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Tests for the constellation optimizer's quaternion manifold.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 */

#include "catch_amalgamated.hpp"

#include "constellation/optimizer/internal_math.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <vector>

using namespace xrt::tracking::constellation::optimizer;

using Eigen::AngleAxisd;
using Eigen::Matrix;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

constexpr double kEpsilon = 1e-9;

Quaterniond
axisAngle(double angle, const Vector3d &axis)
{
	return Quaterniond(AngleAxisd(angle, axis.normalized()));
}

//! Base points, including the identity and ones near the pi boundary where the double cover matters most.
std::vector<Quaterniond>
basePoints()
{
	return {
	    Quaterniond::Identity(),
	    axisAngle(0.3, Vector3d(1, 0, 0)),
	    axisAngle(-1.2, Vector3d(4, -7, 3)),
	    axisAngle(2.5, Vector3d(-1, -2, -3)),
	    axisAngle(M_PI - 1e-3, Vector3d(-11, 23, 91)),
	    // Same rotation as the one above it, written with a negative w.
	    Quaterniond(-axisAngle(M_PI - 1e-3, Vector3d(-11, 23, 91)).coeffs()),
	};
}

//! Tangent steps, all strictly shorter than pi so that they are their own shortest representation.
std::vector<Vector3d>
tangentSteps()
{
	return {
	    Vector3d::Zero(),         Vector3d(1e-8, -2e-8, 3e-8), Vector3d(0.1, 0, 0),
	    Vector3d(0.2, -0.4, 0.3), Vector3d(-1.0, 0.5, 1.5),    Vector3d(1, -2, 0.5).normalized() * (M_PI - 1e-3),
	};
}

Quaterniond
plus(const Quaterniond &x, const Vector3d &delta)
{
	Quaterniond result;
	REQUIRE(QuaternionManifoldFunctor{}.Plus(x.coeffs().data(), delta.data(), result.coeffs().data()));
	return result;
}

Vector3d
minus(const Quaterniond &y, const Quaterniond &x)
{
	Vector3d result;
	REQUIRE(QuaternionManifoldFunctor{}.Minus(y.coeffs().data(), x.coeffs().data(), result.data()));
	return result;
}

//! Whether two unit quaternions are the same rotation, in either of their two signs.
void
requireSameRotation(const Quaterniond &a, const Quaterniond &b)
{
	CAPTURE(a.coeffs().transpose(), b.coeffs().transpose());
	const double distance = std::min((a.coeffs() - b.coeffs()).norm(), (a.coeffs() + b.coeffs()).norm());
	REQUIRE(distance < kEpsilon);
}

template <typename A, typename B>
void
requireNear(const Eigen::MatrixBase<A> &a, const Eigen::MatrixBase<B> &b)
{
	CAPTURE(a, b);
	REQUIRE(a.rows() == b.rows());
	REQUIRE(a.cols() == b.cols());
	REQUIRE((a - b).cwiseAbs().maxCoeff() < kEpsilon);
}

/*!
 * The sensor fusion marginalization prior relies on the minus jacobian being the left inverse of the plus jacobian at
 * the same point, for every manifold it puts a block on.
 */
void
requireMinusJacobianInvertsPlus(const ceres::Manifold &manifold, const double *x)
{
	const int ambient = manifold.AmbientSize();
	const int tangent = manifold.TangentSize();

	Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> plus_jacobian(ambient, tangent);
	Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> minus_jacobian(tangent, ambient);

	REQUIRE(manifold.PlusJacobian(x, plus_jacobian.data()));
	REQUIRE(manifold.MinusJacobian(x, minus_jacobian.data()));

	requireNear(minus_jacobian * plus_jacobian, Eigen::MatrixXd::Identity(tangent, tangent));
}

} // namespace

TEST_CASE("QuaternionManifoldFunctor Plus")
{
	SECTION("A zero step stays put")
	{
		for (const Quaterniond &x : basePoints()) {
			requireNear(plus(x, Vector3d::Zero()).coeffs(), x.coeffs());
		}
	}

	SECTION("Steps are applied on the right, in the local frame")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());

				const Quaterniond expected =
				    delta.norm() == 0.0 ? x : x * axisAngle(delta.norm(), delta.normalized());

				requireSameRotation(plus(x, delta), expected);
			}
		}
	}

	SECTION("The result stays a unit quaternion")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());
				REQUIRE_THAT(plus(x, delta).norm(), Catch::Matchers::WithinAbs(1.0, kEpsilon));
			}
		}
	}
}

TEST_CASE("QuaternionManifoldFunctor Minus")
{
	SECTION("A point minus itself is zero")
	{
		for (const Quaterniond &x : basePoints()) {
			CAPTURE(x.coeffs().transpose());
			requireNear(minus(x, x), Vector3d::Zero());
		}
	}

	SECTION("Minus undoes Plus")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Vector3d &delta : tangentSteps()) {
				CAPTURE(x.coeffs().transpose(), delta.transpose());
				requireNear(minus(plus(x, delta), x), delta);
			}
		}
	}

	SECTION("Plus undoes Minus")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Quaterniond &y : basePoints()) {
				CAPTURE(x.coeffs().transpose(), y.coeffs().transpose());
				requireSameRotation(plus(x, minus(y, x)), y);
			}
		}
	}

	SECTION("The sign of either quaternion does not matter")
	{
		for (const Quaterniond &x : basePoints()) {
			for (const Quaterniond &y : basePoints()) {
				CAPTURE(x.coeffs().transpose(), y.coeffs().transpose());

				const Quaterniond neg_x(-x.coeffs());
				const Quaterniond neg_y(-y.coeffs());
				const Vector3d expected = minus(y, x);

				requireNear(minus(neg_y, x), expected);
				requireNear(minus(y, neg_x), expected);
				requireNear(minus(neg_y, neg_x), expected);
			}
		}
	}

	SECTION("The shortest way round is taken")
	{
		const Vector3d axis = Vector3d(3, -1, 2).normalized();

		for (const Quaterniond &x : basePoints()) {
			CAPTURE(x.coeffs().transpose());

			// Three quarters of a turn one way is a quarter turn the other.
			const Quaterniond y = x * axisAngle(1.5 * M_PI, axis);
			requireNear(minus(y, x), -0.5 * M_PI * axis);

			for (const Quaterniond &other : basePoints()) {
				REQUIRE(minus(other, x).norm() <= M_PI + kEpsilon);
			}
		}
	}
}

TEST_CASE("QuaternionManifoldFunctor through Ceres")
{
	QuaternionManifold quaternion_manifold;
	PoseManifold pose_manifold;
	PoseWithVelocityManifold pose_velocity_manifold;

	REQUIRE(quaternion_manifold.AmbientSize() == 4);
	REQUIRE(quaternion_manifold.TangentSize() == 3);

	SECTION("Quaternion minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());
			requireMinusJacobianInvertsPlus(quaternion_manifold, q.coeffs().data());
		}
	}

	SECTION("Pose minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());

			Matrix<double, 7, 1> pose;
			pose << 0.5, -1.0, 2.0, q.coeffs();
			requireMinusJacobianInvertsPlus(pose_manifold, pose.data());
		}
	}

	SECTION("Pose with velocity minus jacobian is the left inverse of plus jacobian")
	{
		for (const Quaterniond &q : basePoints()) {
			CAPTURE(q.coeffs().transpose());

			Matrix<double, 10, 1> pose_velocity;
			pose_velocity << 0.5, -1.0, 2.0, q.coeffs(), 0.1, 0.2, -0.3;
			requireMinusJacobianInvertsPlus(pose_velocity_manifold, pose_velocity.data());
		}
	}
}
