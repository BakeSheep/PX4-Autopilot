/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include "VectoredQuadAllocator.hpp"

using namespace vectored_quad;

namespace
{

RotorGeometry makeX2GeometryFLU()
{
	RotorGeometry g{};
	const double pos[4][3] {
		{-0.14, -0.18, 0.05},
		{-0.14,  0.18, 0.05},
		{ 0.14,  0.18, 0.08},
		{ 0.14, -0.18, 0.08}
	};
	const double react[4] {0.0201, -0.0201, 0.0201, -0.0201};

	for (int i = 0; i < 4; ++i) {
		for (int c = 0; c < 3; ++c) {
			g.positions[i][c] = pos[i][c];
		}

		const double norm = std::sqrt(pos[i][0] * pos[i][0] + pos[i][1] * pos[i][1]);
		g.axes[i][0] = pos[i][0] / norm;
		g.axes[i][1] = pos[i][1] / norm;
		g.axes[i][2] = 0.0;
		g.reaction[i] = react[i];
		g.thrust_max[i] = 13.0;
		g.tilt_min[i] = -0.7853981633974483;
		g.tilt_max[i] =  0.7853981633974483;
	}

	g.nominal_thrust_dir[0] = 0.0;
	g.nominal_thrust_dir[1] = 0.0;
	g.nominal_thrust_dir[2] = 1.0;
	return g;
}

RotorGeometry makeX2GeometryFRD()
{
	RotorGeometry g = makeX2GeometryFLU();

	// C_b = diag(1, -1, -1)
	for (int i = 0; i < 4; ++i) {
		g.positions[i][1] = -g.positions[i][1];
		g.positions[i][2] = -g.positions[i][2];
		g.axes[i][1] = -g.axes[i][1];
		g.axes[i][2] = -g.axes[i][2];
	}

	g.nominal_thrust_dir[0] = 0.0;
	g.nominal_thrust_dir[1] = 0.0;
	g.nominal_thrust_dir[2] = -1.0;
	return g;
}

} // namespace

TEST(VectoredQuadAllocatorTest, GoldenSequenceParityWithPython)
{
	VectoredQuadAllocator alloc;
	ASSERT_TRUE(alloc.configure(makeX2GeometryFLU()));

	const double com[3] {0.0, 0.0, 0.054};
	const double tol[4] {1.325 * 9.81 * 0.02, 0.02, 0.02, 0.01};
	const double R_eye[3][3] {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
	const double R_tilted[3][3] {
		{0.8127969124001493, -0.5809511994330471, -0.04309156611319746},
		{0.5560642854794203,  0.7957708585184408, -0.23987757533184606},
		{0.17364817766693036, 0.17101007166283438, 0.9698463103929542}
	};

	// Step 1: Hover
	{
		const double f[3] {0.0, 0.0, 13.0};
		const double t[3] {0.0, 0.0, 0.0};
		const double meas[4] {0.0, 0.0, 0.0, 0.0};
		auto res = alloc.allocate(f, t, meas, com, 0.01, R_eye, tol);
		EXPECT_TRUE(res.success);
		EXPECT_FALSE(res.saturated);
		EXPECT_TRUE(res.protection_met);
		EXPECT_EQ(res.iterations, 2);
		EXPECT_EQ(res.motor_iterations, 1);

		for (int i = 0; i < 4; ++i) {
			EXPECT_NEAR(res.rotor_thrusts[i], 3.25, 1e-10);
			EXPECT_NEAR(res.tilt_angles[i], 0.0, 1e-10);
		}
	}

	// Step 2: Tilted + lateral force
	{
		const double f[3] {3.990086932111777, -1.4017399834356992, 12.936936704375904};
		const double t[3] {0.15, -0.12, 0.05};
		const double meas[4] {0.0, 0.0, 0.0, 0.0};
		auto res = alloc.allocate(f, t, meas, com, 0.01, R_tilted, tol);
		EXPECT_TRUE(res.success);
		EXPECT_TRUE(res.saturated);
		EXPECT_TRUE(res.protection_met);
		EXPECT_EQ(res.iterations, 3);
		EXPECT_EQ(res.motor_iterations, 2);

		const double exp_T[4] {3.550450957050049, 2.7230703193212684, 4.395688953369159, 2.7349750743860244};
		const double exp_a[4] {-0.031415926535897934, 0.031415926535897934, 0.031415926535897934, -0.031415926535897934};

		for (int i = 0; i < 4; ++i) {
			EXPECT_NEAR(res.rotor_thrusts[i], exp_T[i], 1e-9);
			EXPECT_NEAR(res.tilt_angles[i], exp_a[i], 1e-9);
		}
	}

	// Step 3: Lagged measured angles
	{
		const double f[3] {3.990086932111777, -1.4017399834356992, 12.936936704375904};
		const double t[3] {0.20, -0.18, 0.04};
		const double meas[4] {0.02, -0.01, 0.03, -0.02};
		auto res = alloc.allocate(f, t, meas, com, 0.01, R_tilted, tol);
		EXPECT_TRUE(res.success);
		EXPECT_EQ(res.iterations, 3);
		EXPECT_EQ(res.motor_iterations, 2);

		const double exp_T[4] {3.657081671842474, 2.387472465402087, 4.861388533697054, 2.492890774054832};

		for (int i = 0; i < 4; ++i) {
			EXPECT_NEAR(res.rotor_thrusts[i], exp_T[i], 1e-9);
		}
	}

	// Step 4: Large demand
	{
		const double f[3] {29.4237687230938, -2.5803886803252074, 9.622028288689268};
		const double t[3] {0.4, -0.3, 0.1};
		const double meas[4] {0.05, -0.04, 0.06, -0.05};
		auto res = alloc.allocate(f, t, meas, com, 0.01, R_tilted, tol);
		EXPECT_TRUE(res.success);
		const double exp_T[4] {5.9317235398499655, 0.18715558242613506, 8.121461386608908, 0.21031465665279736};

		for (int i = 0; i < 4; ++i) {
			EXPECT_NEAR(res.rotor_thrusts[i], exp_T[i], 1e-8);
		}
	}
}

TEST(VectoredQuadAllocatorTest, MotorDynamicsAndGovernorParity)
{
	// Motor dynamics test
	VectoredQuadAllocator alloc;
	ASSERT_TRUE(alloc.configure(makeX2GeometryFLU(), AllocationTuning{}, MotorResponse{0.02, 0.03}));
	const double com[3] {0.0, 0.0, 0.054};
	const double tol[4] {1.325 * 9.81 * 0.02, 0.02, 0.02, 0.01};
	const double R_eye[3][3] {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
	const double f[3] {1.2, -0.8, 13.0};
	const double t[3] {0.1, -0.08, 0.03};
	const double meas0[4] {0.0, 0.0, 0.0, 0.0};

	auto r1 = alloc.allocate(f, t, meas0, com, 0.01, R_eye, tol);
	EXPECT_FALSE(r1.success);

	for (int i = 0; i < 4; ++i) {
		EXPECT_NEAR(r1.rotor_thrusts[i], 5.0, 1e-9);
		EXPECT_NEAR(r1.estimated_thrusts[i], 1.967346701436833, 1e-9);
	}

	const double meas1[4] {0.02, 0.02, -0.02, -0.02};
	auto r2 = alloc.allocate(f, t, meas1, com, 0.01, R_eye, tol);
	EXPECT_TRUE(r2.success);
	const double exp_T2[4] {5.358202361666157, 4.373582486598082, 6.832513388846101, 4.351120640821321};

	for (int i = 0; i < 4; ++i) {
		EXPECT_NEAR(r2.rotor_thrusts[i], exp_T2[i], 1e-8);
	}

	// Governor saturation test
	VectoredQuadAllocator alloc_gov;
	ASSERT_TRUE(alloc_gov.configure(makeX2GeometryFLU()));
	const double prev[8] {4.0, 4.0, 4.0, 4.0, 0.35, -0.35, -0.35, 0.35};
	alloc_gov.setWarmStartState(prev, prev, prev);
	const double fg[3] {18.0, 12.0, 32.0};
	const double tg[3] {0.35, -0.25, 0.08};
	const double mg[4] {0.35, -0.35, -0.35, 0.35};
	auto rg = alloc_gov.allocate(fg, tg, mg, com, 0.01, R_eye, tol);
	EXPECT_TRUE(rg.success);
	EXPECT_FALSE(rg.protection_met);
	EXPECT_EQ(rg.governor_trials, 1);
	EXPECT_NEAR(rg.rotor_thrusts[0], 7.020155792920812, 1e-8);
	EXPECT_NEAR(rg.rotor_thrusts[1], 9.0, 1e-8);
	EXPECT_NEAR(rg.tilt_angles[0], 0.3268740706692285, 1e-8);
}

TEST(VectoredQuadAllocatorTest, FluEnuToFrdNedInvariance)
{
	VectoredQuadAllocator alloc_flu;
	VectoredQuadAllocator alloc_frd;
	ASSERT_TRUE(alloc_flu.configure(makeX2GeometryFLU()));
	ASSERT_TRUE(alloc_frd.configure(makeX2GeometryFRD()));

	const double com_flu[3] {0.01, -0.005, 0.054};
	const double com_frd[3] {0.01,  0.005, -0.054};
	const double tol[4] {0.26, 0.02, 0.02, 0.01};

	const double R_flu[3][3] {
		{0.8127969124001493, -0.5809511994330471, -0.04309156611319746},
		{0.5560642854794203,  0.7957708585184408, -0.23987757533184606},
		{0.17364817766693036, 0.17101007166283438, 0.9698463103929542}
	};
	// R_frd_to_ned = C_w * R_flu_to_enu * C_b^T, C_w = [[0,1,0],[1,0,0],[0,0,-1]], C_b = diag(1,-1,-1)
	const double Cw[3][3] {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}};
	const double Cb[3] {1.0, -1.0, -1.0};
	double R_frd[3][3] {};

	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 3; ++c) {
			double sum = 0.0;

			for (int k = 0; k < 3; ++k) {
				sum += Cw[r][k] * R_flu[k][c] * Cb[c];
			}

			R_frd[r][c] = sum;
		}
	}

	const double f_flu[3] {3.2, -1.7, 13.4};
	const double t_flu[3] {0.18, -0.14, 0.06};
	const double f_frd[3] {f_flu[0], -f_flu[1], -f_flu[2]};
	const double t_frd[3] {t_flu[0], -t_flu[1], -t_flu[2]};
	const double meas[4] {0.03, -0.02, 0.04, -0.01};

	auto res_flu = alloc_flu.allocate(f_flu, t_flu, meas, com_flu, 0.01, R_flu, tol);
	auto res_frd = alloc_frd.allocate(f_frd, t_frd, meas, com_frd, 0.01, R_frd, tol);

	EXPECT_EQ(res_flu.success, res_frd.success);
	EXPECT_EQ(res_flu.iterations, res_frd.iterations);
	EXPECT_EQ(res_flu.motor_iterations, res_frd.motor_iterations);

	for (int i = 0; i < 4; ++i) {
		EXPECT_NEAR(res_flu.rotor_thrusts[i], res_frd.rotor_thrusts[i], 1e-11);
		EXPECT_NEAR(res_flu.tilt_angles[i], res_frd.tilt_angles[i], 1e-11);
	}

	for (int c = 0; c < 3; ++c) {
		EXPECT_NEAR(res_flu.estimated_force[c] * Cb[c], res_frd.estimated_force[c], 1e-11);
		EXPECT_NEAR(res_flu.estimated_torque[c] * Cb[c], res_frd.estimated_torque[c], 1e-11);
	}
}

TEST(VectoredQuadAllocatorTest, ServoAngleEstimatorTracksWithDelayAndRateLimit)
{
	ServoAngleEstimator est;
	est.configure(3.0, 0.02, 0.01);
	est.reset();

	const double cmd[4] {0.5, -0.5, 0.2, -0.2};
	double out[4] {};

	// First step at 5 ms should still be delayed at 0
	est.update(cmd, 0.005, out);
	EXPECT_NEAR(out[0], 0.0, 1e-9);

	// After 500 ms it should converge to commanded angles
	for (int k = 0; k < 100; ++k) {
		est.update(cmd, 0.005, out);
	}

	for (int i = 0; i < 4; ++i) {
		EXPECT_NEAR(out[i], cmd[i], 1e-3);
	}
}
