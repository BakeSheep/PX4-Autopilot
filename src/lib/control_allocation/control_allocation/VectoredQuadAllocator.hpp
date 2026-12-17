/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <math.h>
#include <cstdint>

namespace vectored_quad
{

enum class SolverStatus : uint8_t {
	Converged = 0,
	IterationLimit,
	LinearFailure,
	NonfiniteStep,
	Stalled,
	InvalidInput,
	Skipped
};

enum class ControlStatus : uint8_t {
	Normal = 0,
	Degraded,
	Unrecoverable
};

struct RotorGeometry {
	// Rotor positions in body frame [m] (4 x 3)
	double positions[4][3] {};
	// Unit hinge rotation axes in body frame (4 x 3)
	double axes[4][3] {};
	// Signed reaction torque coefficient k_i [N*m / N]
	double reaction[4] {};
	// Per-motor maximum thrust [N]
	double thrust_max[4] {13.0, 13.0, 13.0, 13.0};
	// Per-servo tilt limits [rad]
	double tilt_min[4] {-0.7853981633974483, -0.7853981633974483, -0.7853981633974483, -0.7853981633974483};
	double tilt_max[4] {0.7853981633974483, 0.7853981633974483, 0.7853981633974483, 0.7853981633974483};
	// Nominal thrust direction at zero tilt: [0, 0, -1] for PX4 FRD, [0, 0, +1] for DroneSim FLU
	double nominal_thrust_dir[3] {0.0, 0.0, -1.0};
};

struct AllocationTuning {
	double vertical_force_weight{30.0};
	double torque_weights[3] {100.0, 100.0, 60.0};
	double lateral_force_soft_limit{20.0};
	double thrust_regularization{0.002};
	double tilt_regularization{0.02};
	double measured_lateral_scale{0.02};
	double measured_thrust_regularization{0.01};
	double tilt_rate_deg_s{180.0};
	double thrust_rate_n_s{500.0};
	int max_iterations{12};
};

struct MotorResponse {
	double rise_s{0.0};
	double fall_s{0.0};

	void predict(const double current[4], const double command[4], double dt, double out[4]) const;
	void commandFor(const double current[4], const double predicted[4], double dt, double out[4]) const;
};

/**
 * Lightweight fixed-buffer servo dynamics estimator (transport delay + rate limit + 1st-order lag).
 * Used when physical servos do not provide direct angle feedback.
 */
class ServoAngleEstimator
{
public:
	static constexpr int kBufSize = 32;

	void configure(double slew_rate_rad_s, double tau_s, double delay_s);
	void reset(const double initial_angles[4] = nullptr);
	void update(const double commanded_angles[4], double dt, double estimated_out[4]);
	void getAngles(double out[4]) const;

private:
	double _slew_rate_rad_s{4.1887902047863905}; // 240 deg/s
	double _tau_s{0.02};
	double _delay_s{0.01};
	double _state[4] {};
	double _ring[kBufSize][4] {};
	double _ring_dt[kBufSize] {};
	int _head{0};
	int _count{0};
};

struct AllocationResult {
	double rotor_thrusts[4] {};
	double tilt_angles[4] {};
	double predicted_force[3] {};
	double predicted_torque[3] {};
	double estimated_force[3] {};
	double estimated_torque[3] {};
	double unallocated_force[3] {};
	double unallocated_torque[3] {};
	double planned_residual[6] {};
	double estimated_thrusts[4] {};
	bool active_bounds[8] {};
	bool torque_achieved{false};
	bool saturated{false};
	bool success{false};
	bool protection_met{true};
	double lateral_scale{1.0};
	int iterations{0};
	int motor_iterations{0};
	int governor_trials{0};
	SolverStatus joint_status{SolverStatus::Converged};
	SolverStatus motor_status{SolverStatus::Converged};
	ControlStatus control_status{ControlStatus::Normal};
};

/**
 * Bounded two-stage nonlinear thrust-vectoring quadrotor allocator.
 * Direct deterministic C++ port of DroneSim VectoredAllocator (no heap allocation).
 */
class VectoredQuadAllocator
{
public:
	VectoredQuadAllocator() = default;

	bool configure(const RotorGeometry &geometry,
		       const AllocationTuning &tuning = AllocationTuning{},
		       const MotorResponse &motor_response = MotorResponse{});

	void reset();

	// State accessors for testing/warm-start inspection
	void setWarmStartState(const double previous[8], const double last_plan[8], const double est_thrusts[4]);
	bool hasValidOutput() const { return _has_valid_output; }
	const double *previousCommand() const { return _previous; }

	/**
	 * Compute effectiveness matrix B(angles) [6x4] and dB/d(angle) [6x4] in body frame.
	 */
	void effectiveness(const double angles[4], const double center_of_mass[3],
			   double matrix_out[6][4], double deriv_out[6][4]);

	void wrenchVector(const double thrusts[4], const double angles[4],
			  const double center_of_mass[3], double out[6]);

	/**
	 * Run two-stage bounded allocation + optional lateral-force protection governor.
	 *
	 * @param force_body            Requested body force [N]
	 * @param torque_body           Requested body torque [N*m]
	 * @param measured_angles       Measured or estimated hinge angles [rad]
	 * @param center_of_mass        Vehicle CoM in body frame [m]
	 * @param dt                    Control period [s] (> 0)
	 * @param body_to_world         3x3 rotation matrix R (body -> world, row-major)
	 * @param protection_tolerance  Optional 4-element positive tolerances: [world_z_N, tau_x, tau_y, tau_z], or nullptr
	 */
	AllocationResult allocate(const double force_body[3],
				  const double torque_body[3],
				  const double measured_angles[4],
				  const double center_of_mass[3],
				  double dt,
				  const double body_to_world[3][3],
				  const double *protection_tolerance = nullptr);

private:
	void updateBasis(const double com[3]);

	static bool solveLinearSystem(int n, double a[8][8], double b[8], double x_out[8]);

	static bool boundedStep(int n, const double hessian[8][8], const double gradient[8],
				const double x[8], const double lo[8], const double hi[8],
				double delta_out[8]);

	static bool isStationary(int n, const double x[8], const double gradient[8],
				 const double hessian[8][8], const double lo[8], const double hi[8]);

	void solveJoint(const double target[6], const double weight[6][6], const double com[3],
			double x[8], const double lo[8], const double hi[8],
			SolverStatus &status_out, int &iters_out);

	void solveMotors(const double target[6], const double weight[6][6],
			 const double matrix[6][4], const double planned[4],
			 double x[4], const double lo[4], const double hi[4],
			 SolverStatus &status_out, int &iters_out);

	void runTrial(const double target[6], const double angles[4], const double com[3],
		      double dt, const double rotation[3][3],
		      const double command_lo[8], const double command_hi[8],
		      AllocationResult &result_out, double plan_out[8]);

	RotorGeometry _geometry{};
	AllocationTuning _tuning{};
	MotorResponse _motor_response{};

	double _slew[8] {};
	double _lower[8] {};
	double _upper[8] {};
	double _variable_scale[8] {};
	double _reg[8] {};

	// Rodrigues direction basis for each rotor (3 basis vectors x 4 rotors x 3 coords)
	double _dir_base[4][3] {};
	double _dir_cos[4][3] {};
	double _dir_sin[4][3] {};

	// Cached wrench basis for current CoM (6 x 4 each)
	bool _basis_valid{false};
	double _cached_com[3] {};
	double _wrench_base[6][4] {};
	double _wrench_cos[6][4] {};
	double _wrench_sin[6][4] {};

	// Persistent state across control steps
	double _previous[8] {};
	double _last_plan[8] {};
	double _estimated_thrusts[4] {};
	bool _has_valid_output{false};
	bool _configured{false};
};

} // namespace vectored_quad
