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

#include "VectoredQuadAllocator.hpp"

#include <float.h>
#include <cstring>

namespace vectored_quad
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

inline double minVal(double a, double b)
{
	return (a < b) ? a : b;
}

inline double maxVal(double a, double b)
{
	return (a > b) ? a : b;
}

inline void swapVal(double &a, double &b)
{
	const double tmp = a;
	a = b;
	b = tmp;
}

inline double clampVal(double v, double lo, double hi)
{
	return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline bool isFiniteArray(const double *arr, int n)
{
	for (int i = 0; i < n; ++i) {
		if (!isfinite(arr[i])) {
			return false;
		}
	}

	return true;
}

inline void cross3(const double a[3], const double b[3], double out[3])
{
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}

inline double dot3(const double a[3], const double b[3])
{
	return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline void mat3Vec3(const double m[3][3], const double v[3], double out[3])
{
	for (int r = 0; r < 3; ++r) {
		out[r] = m[r][0] * v[0] + m[r][1] * v[1] + m[r][2] * v[2];
	}
}

inline void mat3TVec3(const double m[3][3], const double v[3], double out[3])
{
	for (int c = 0; c < 3; ++c) {
		out[c] = m[0][c] * v[0] + m[1][c] * v[1] + m[2][c] * v[2];
	}
}

} // namespace

void MotorResponse::predict(const double current[4], const double command[4], double dt, double out[4]) const
{
	for (int i = 0; i < 4; ++i) {
		const double tau = (command[i] >= current[i]) ? rise_s : fall_s;
		const double gain = -expm1(-dt / maxVal(tau, 1e-12));
		out[i] = current[i] + gain * (command[i] - current[i]);
	}
}

void MotorResponse::commandFor(const double current[4], const double predicted[4], double dt, double out[4]) const
{
	for (int i = 0; i < 4; ++i) {
		const double tau = (predicted[i] >= current[i]) ? rise_s : fall_s;
		const double gain = -expm1(-dt / maxVal(tau, 1e-12));
		out[i] = current[i] + (predicted[i] - current[i]) / gain;
	}
}

void ServoAngleEstimator::configure(double slew_rate_rad_s, double tau_s, double delay_s)
{
	_slew_rate_rad_s = (isfinite(slew_rate_rad_s) && slew_rate_rad_s > 0.0) ? slew_rate_rad_s : 4.1887902047863905;
	_tau_s = (isfinite(tau_s) && tau_s >= 0.0) ? tau_s : 0.0;
	_delay_s = (isfinite(delay_s) && delay_s >= 0.0) ? delay_s : 0.0;
}

void ServoAngleEstimator::reset(const double initial_angles[4])
{
	for (int i = 0; i < 4; ++i) {
		_state[i] = (initial_angles != nullptr && isfinite(initial_angles[i])) ? initial_angles[i] : 0.0;
	}

	for (int k = 0; k < kBufSize; ++k) {
		for (int i = 0; i < 4; ++i) {
			_ring[k][i] = _state[i];
		}

		_ring_dt[k] = 0.0;
	}

	_head = 0;
	_count = 1;
}

void ServoAngleEstimator::update(const double commanded_angles[4], double dt, double estimated_out[4])
{
	if (!isfinite(dt) || dt <= 0.0) {
		getAngles(estimated_out);
		return;
	}

	// Push latest command into ring buffer
	_head = (_head + 1) % kBufSize;

	for (int i = 0; i < 4; ++i) {
		_ring[_head][i] = isfinite(commanded_angles[i]) ? commanded_angles[i] : _state[i];
	}

	_ring_dt[_head] = dt;

	if (_count < kBufSize) {
		++_count;
	}

	// Walk back by _delay_s to pick delayed command
	double delayed[4] {};

	if (_delay_s <= 1e-9) {
		for (int i = 0; i < 4; ++i) {
			delayed[i] = _ring[_head][i];
		}

	} else {
		double acc_dt = 0.0;
		int idx = _head;

		for (int steps = 1; steps < _count; ++steps) {
			acc_dt += _ring_dt[idx];
			idx = (idx - 1 + kBufSize) % kBufSize;

			if (acc_dt >= _delay_s) {
				break;
			}
		}

		for (int i = 0; i < 4; ++i) {
			delayed[i] = _ring[idx][i];
		}
	}

	// Apply 1st-order lag followed by slew-rate limiting
	const double alpha = (_tau_s > 1e-9) ? (-expm1(-dt / _tau_s)) : 1.0;
	const double max_step = _slew_rate_rad_s * dt;

	for (int i = 0; i < 4; ++i) {
		const double lag_step = alpha * (delayed[i] - _state[i]);
		_state[i] += clampVal(lag_step, -max_step, max_step);
		estimated_out[i] = _state[i];
	}
}

void ServoAngleEstimator::getAngles(double out[4]) const
{
	for (int i = 0; i < 4; ++i) {
		out[i] = _state[i];
	}
}

bool VectoredQuadAllocator::configure(const RotorGeometry &geometry,
				      const AllocationTuning &tuning,
				      const MotorResponse &motor_response)
{
	if (!isfinite(tuning.tilt_rate_deg_s) || !isfinite(tuning.thrust_rate_n_s)
	    || tuning.tilt_rate_deg_s <= 0.0 || tuning.thrust_rate_n_s <= 0.0
	    || tuning.max_iterations < 1) {
		return false;
	}

	if (!isfinite(motor_response.rise_s) || !isfinite(motor_response.fall_s)
	    || motor_response.rise_s < 0.0 || motor_response.fall_s < 0.0) {
		return false;
	}

	const double nom_norm = sqrt(dot3(geometry.nominal_thrust_dir, geometry.nominal_thrust_dir));

	if (!isfinite(nom_norm) || nom_norm < 1e-9) {
		return false;
	}

	_geometry = geometry;
	_tuning = tuning;
	_motor_response = motor_response;

	const double z_dir[3] {
		geometry.nominal_thrust_dir[0] / nom_norm,
		geometry.nominal_thrust_dir[1] / nom_norm,
		geometry.nominal_thrust_dir[2] / nom_norm
	};

	const double tilt_rate_rad_s = tuning.tilt_rate_deg_s * (kPi / 180.0);

	for (int i = 0; i < 4; ++i) {
		if (!isFiniteArray(geometry.positions[i], 3) || !isFiniteArray(geometry.axes[i], 3)
		    || !isfinite(geometry.reaction[i])
		    || !isfinite(geometry.thrust_max[i]) || geometry.thrust_max[i] <= 0.0
		    || !isfinite(geometry.tilt_min[i]) || !isfinite(geometry.tilt_max[i])
		    || geometry.tilt_max[i] <= geometry.tilt_min[i]) {
			return false;
		}

		const double ax_norm = sqrt(dot3(geometry.axes[i], geometry.axes[i]));

		if (ax_norm < 1e-9) {
			return false;
		}

		double a[3] {
			geometry.axes[i][0] / ax_norm,
			geometry.axes[i][1] / ax_norm,
			geometry.axes[i][2] / ax_norm
		};

		for (int c = 0; c < 3; ++c) {
			_geometry.axes[i][c] = a[c];
		}

		const double a_dot_z = dot3(a, z_dir);
		double a_cross_z[3] {};
		cross3(a, z_dir, a_cross_z);

		for (int c = 0; c < 3; ++c) {
			_dir_base[i][c] = a[c] * a_dot_z;
			_dir_cos[i][c] = z_dir[c] - _dir_base[i][c];
			_dir_sin[i][c] = a_cross_z[c];
		}

		_slew[i] = tuning.thrust_rate_n_s;
		_slew[4 + i] = tilt_rate_rad_s;
		_lower[i] = 0.0;
		_lower[4 + i] = geometry.tilt_min[i];
		_upper[i] = geometry.thrust_max[i];
		_upper[4 + i] = geometry.tilt_max[i];
		_variable_scale[i] = geometry.thrust_max[i];
		_variable_scale[4 + i] = geometry.tilt_max[i] - geometry.tilt_min[i];
		_reg[i] = tuning.thrust_regularization;
		_reg[4 + i] = tuning.tilt_regularization;
	}

	_basis_valid = false;
	_configured = true;
	reset();
	return true;
}

void VectoredQuadAllocator::reset()
{
	std::memset(_previous, 0, sizeof(_previous));
	std::memset(_last_plan, 0, sizeof(_last_plan));
	std::memset(_estimated_thrusts, 0, sizeof(_estimated_thrusts));
	_has_valid_output = false;
}

void VectoredQuadAllocator::setWarmStartState(const double previous[8], const double last_plan[8],
		const double est_thrusts[4])
{
	for (int i = 0; i < 8; ++i) {
		_previous[i] = previous[i];
		_last_plan[i] = last_plan[i];
	}

	for (int i = 0; i < 4; ++i) {
		_estimated_thrusts[i] = est_thrusts[i];
	}
}

void VectoredQuadAllocator::updateBasis(const double com[3])
{
	if (_basis_valid
	    && fabs(_cached_com[0] - com[0]) < 1e-12
	    && fabs(_cached_com[1] - com[1]) < 1e-12
	    && fabs(_cached_com[2] - com[2]) < 1e-12) {
		return;
	}

	for (int i = 0; i < 4; ++i) {
		const double arm[3] {
			_geometry.positions[i][0] - com[0],
			_geometry.positions[i][1] - com[1],
			_geometry.positions[i][2] - com[2]
		};
		const double react = _geometry.reaction[i];

		auto fillCol = [&](const double dir[3], double out[6][4]) {
			double tau[3] {};
			cross3(arm, dir, tau);

			for (int c = 0; c < 3; ++c) {
				out[c][i] = dir[c];
				out[3 + c][i] = tau[c] + react * dir[c];
			}
		};

		fillCol(_dir_base[i], _wrench_base);
		fillCol(_dir_cos[i], _wrench_cos);
		fillCol(_dir_sin[i], _wrench_sin);
	}

	_cached_com[0] = com[0];
	_cached_com[1] = com[1];
	_cached_com[2] = com[2];
	_basis_valid = true;
}

void VectoredQuadAllocator::effectiveness(const double angles[4], const double center_of_mass[3],
		double matrix_out[6][4], double deriv_out[6][4])
{
	updateBasis(center_of_mass);

	for (int i = 0; i < 4; ++i) {
		const double c = cos(angles[i]);
		const double s = sin(angles[i]);

		for (int r = 0; r < 6; ++r) {
			matrix_out[r][i] = _wrench_base[r][i] + _wrench_cos[r][i] * c + _wrench_sin[r][i] * s;
			deriv_out[r][i] = -_wrench_cos[r][i] * s + _wrench_sin[r][i] * c;
		}
	}
}

void VectoredQuadAllocator::wrenchVector(const double thrusts[4], const double angles[4],
		const double center_of_mass[3], double out[6])
{
	updateBasis(center_of_mass);
	double c[4] {};
	double s[4] {};

	for (int i = 0; i < 4; ++i) {
		c[i] = cos(angles[i]);
		s[i] = sin(angles[i]);
	}

	for (int r = 0; r < 6; ++r) {
		double sum = 0.0;

		for (int i = 0; i < 4; ++i) {
			sum += (_wrench_base[r][i] + _wrench_cos[r][i] * c[i] + _wrench_sin[r][i] * s[i]) * thrusts[i];
		}

		out[r] = sum;
	}
}

bool VectoredQuadAllocator::solveLinearSystem(int n, double a[8][8], double b[8], double x_out[8])
{
	// Gaussian elimination with partial pivoting (n <= 8)
	for (int col = 0; col < n; ++col) {
		int pivot = col;
		double max_abs = fabs(a[col][col]);

		for (int row = col + 1; row < n; ++row) {
			const double val = fabs(a[row][col]);

			if (val > max_abs) {
				max_abs = val;
				pivot = row;
			}
		}

		if (!isfinite(max_abs) || max_abs < 1e-14) {
			return false;
		}

		if (pivot != col) {
			for (int j = col; j < n; ++j) {
				swapVal(a[col][j], a[pivot][j]);
			}

			swapVal(b[col], b[pivot]);
		}

		const double diag = a[col][col];

		for (int row = col + 1; row < n; ++row) {
			const double factor = a[row][col] / diag;

			for (int j = col + 1; j < n; ++j) {
				a[row][j] -= factor * a[col][j];
			}

			b[row] -= factor * b[col];
		}
	}

	for (int row = n - 1; row >= 0; --row) {
		double sum = b[row];

		for (int j = row + 1; j < n; ++j) {
			sum -= a[row][j] * x_out[j];
		}

		x_out[row] = sum / a[row][row];

		if (!isfinite(x_out[row])) {
			return false;
		}
	}

	return true;
}

bool VectoredQuadAllocator::boundedStep(int n, const double hessian[8][8], const double gradient[8],
					const double x[8], const double lo[8], const double hi[8],
					double delta_out[8])
{
	double lower[8] {};
	double upper[8] {};
	bool active[8] {};
	bool any_active = false;

	for (int i = 0; i < n; ++i) {
		delta_out[i] = 0.0;
		lower[i] = lo[i] - x[i];
		upper[i] = hi[i] - x[i];
		active[i] = ((lower[i] >= -1e-10) && (gradient[i] > 0.0))
			    || ((upper[i] <= 1e-10) && (gradient[i] < 0.0));
		any_active |= active[i];
	}

	if (!any_active) {
		double a[8][8] {};
		double rhs[8] {};
		double unc[8] {};

		for (int i = 0; i < n; ++i) {
			rhs[i] = -gradient[i];

			for (int j = 0; j < n; ++j) {
				a[i][j] = hessian[i][j];
			}
		}

		if (!solveLinearSystem(n, a, rhs, unc)) {
			return false;
		}

		bool feasible = true;

		for (int i = 0; i < n; ++i) {
			if (unc[i] < lower[i] || unc[i] > upper[i]) {
				feasible = false;
				break;
			}
		}

		if (feasible) {
			for (int i = 0; i < n; ++i) {
				delta_out[i] = unc[i];
			}

			return true;
		}
	}

	const int max_qp_iters = 4 * n + 4;

	for (int iter = 0; iter < max_qp_iters; ++iter) {
		double g[8] {};
		int free_idx[8] {};
		int n_free = 0;

		for (int i = 0; i < n; ++i) {
			double sum = gradient[i];

			for (int j = 0; j < n; ++j) {
				sum += hessian[i][j] * delta_out[j];
			}

			g[i] = sum;

			if (!active[i]) {
				free_idx[n_free++] = i;
			}
		}

		double direction[8] {};

		if (n_free > 0) {
			double sub_a[8][8] {};
			double sub_b[8] {};
			double sub_x[8] {};

			for (int r = 0; r < n_free; ++r) {
				sub_b[r] = -g[free_idx[r]];

				for (int c = 0; c < n_free; ++c) {
					sub_a[r][c] = hessian[free_idx[r]][free_idx[c]];
				}
			}

			if (!solveLinearSystem(n_free, sub_a, sub_b, sub_x)) {
				return false;
			}

			for (int r = 0; r < n_free; ++r) {
				direction[free_idx[r]] = sub_x[r];
			}
		}

		double max_dir = 0.0;

		for (int i = 0; i < n; ++i) {
			max_dir = maxVal(max_dir, fabs(direction[i]));
		}

		if (max_dir < 1e-10) {
			int drop_idx = -1;
			double max_viol = -1.0;

			for (int i = 0; i < n; ++i) {
				if (active[i]
				    && (((delta_out[i] <= lower[i] + 1e-10) && (g[i] < -1e-8))
					|| ((delta_out[i] >= upper[i] - 1e-10) && (g[i] > 1e-8)))) {
					const double ag = fabs(g[i]);

					if (ag > max_viol) {
						max_viol = ag;
						drop_idx = i;
					}
				}
			}

			if (drop_idx < 0) {
				break;
			}

			active[drop_idx] = false;
			continue;
		}

		double best_ratio = DBL_MAX;
		int blocking_idx = 0;

		for (int i = 0; i < n; ++i) {
			double ratio = DBL_MAX;

			if (direction[i] > 1e-12) {
				ratio = (upper[i] - delta_out[i]) / direction[i];

			} else if (direction[i] < -1e-12) {
				ratio = (lower[i] - delta_out[i]) / direction[i];
			}

			if (ratio < best_ratio) {
				best_ratio = ratio;
				blocking_idx = i;
			}
		}

		const double fraction = clampVal(best_ratio, 0.0, 1.0);

		for (int i = 0; i < n; ++i) {
			delta_out[i] = clampVal(delta_out[i] + fraction * direction[i], lower[i], upper[i]);
		}

		if (fraction < 1.0) {
			active[blocking_idx] = true;
		}
	}

	return true;
}

bool VectoredQuadAllocator::isStationary(int n, const double x[8], const double gradient[8],
		const double hessian[8][8], const double lo[8], const double hi[8])
{
	double max_proj = 0.0;

	for (int i = 0; i < n; ++i) {
		const double diag = maxVal(hessian[i][i], 1e-12);
		const double proj = x[i] - clampVal(x[i] - gradient[i] / diag, lo[i], hi[i]);
		max_proj = maxVal(max_proj, fabs(proj));
	}

	return max_proj < 1e-7;
}

void VectoredQuadAllocator::solveJoint(const double target[6], const double weight[6][6], const double com[3],
				       double x[8], const double lo[8], const double hi[8],
				       SolverStatus &status_out, int &iters_out)
{
	const double target_force_norm = sqrt(target[0] * target[0] + target[1] * target[1] + target[2] * target[2]);
	double trim[8] {};

	for (int i = 0; i < 4; ++i) {
		trim[i] = target_force_norm * 0.25;
		trim[4 + i] = 0.0;
	}

	double reg_diag[8] {};

	for (int i = 0; i < 8; ++i) {
		reg_diag[i] = _reg[i] * _variable_scale[i] * _variable_scale[i];
	}

	status_out = SolverStatus::IterationLimit;
	iters_out = 0;

	double x_scaled[8] {};
	double lo_scaled[8] {};
	double hi_scaled[8] {};

	for (int i = 0; i < 8; ++i) {
		lo_scaled[i] = lo[i] / _variable_scale[i];
		hi_scaled[i] = hi[i] / _variable_scale[i];
	}

	for (int iteration = 1; iteration <= _tuning.max_iterations; ++iteration) {
		iters_out = iteration;
		double mat[6][4] {};
		double deriv[6][4] {};
		effectiveness(&x[4], com, mat, deriv);

		double wrench_err[6] {};

		for (int r = 0; r < 6; ++r) {
			double sum = 0.0;

			for (int c = 0; c < 4; ++c) {
				sum += mat[r][c] * x[c];
			}

			wrench_err[r] = sum - target[r];
		}

		double residual[6] {};

		for (int r = 0; r < 6; ++r) {
			double sum = 0.0;

			for (int k = 0; k < 6; ++k) {
				sum += weight[r][k] * wrench_err[k];
			}

			residual[r] = sum;
		}

		// Raw Jacobian J_raw = [mat, deriv * x[:4]] (6 x 8), then jac = (weight @ J_raw) * scale
		double jac[6][8] {};

		for (int r = 0; r < 6; ++r) {
			for (int c = 0; c < 4; ++c) {
				double s_t = 0.0;
				double s_a = 0.0;

				for (int k = 0; k < 6; ++k) {
					s_t += weight[r][k] * mat[k][c];
					s_a += weight[r][k] * (deriv[k][c] * x[c]);
				}

				jac[r][c] = s_t * _variable_scale[c];
				jac[r][4 + c] = s_a * _variable_scale[4 + c];
			}
		}

		double gradient[8] {};
		double hessian[8][8] {};

		for (int i = 0; i < 8; ++i) {
			double g_sum = 0.0;

			for (int r = 0; r < 6; ++r) {
				g_sum += jac[r][i] * residual[r];
			}

			gradient[i] = g_sum + _reg[i] * (x[i] - trim[i]) * _variable_scale[i];
			x_scaled[i] = x[i] / _variable_scale[i];

			for (int j = i; j < 8; ++j) {
				double h_sum = 0.0;

				for (int r = 0; r < 6; ++r) {
					h_sum += jac[r][i] * jac[r][j];
				}

				if (i == j) {
					h_sum += reg_diag[i];
				}

				hessian[i][j] = h_sum;
				hessian[j][i] = h_sum;
			}
		}

		if (isStationary(8, x_scaled, gradient, hessian, lo_scaled, hi_scaled)) {
			status_out = SolverStatus::Converged;
			break;
		}

		double delta_scaled[8] {};

		if (!boundedStep(8, hessian, gradient, x_scaled, lo_scaled, hi_scaled, delta_scaled)) {
			status_out = SolverStatus::LinearFailure;
			break;
		}

		double step[8] {};

		for (int i = 0; i < 8; ++i) {
			step[i] = delta_scaled[i] * _variable_scale[i];
		}

		if (!isFiniteArray(step, 8)) {
			status_out = SolverStatus::NonfiniteStep;
			break;
		}

		double cost = 0.0;

		for (int r = 0; r < 6; ++r) {
			cost += residual[r] * residual[r];
		}

		for (int i = 0; i < 8; ++i) {
			const double d = x[i] - trim[i];
			cost += _reg[i] * d * d;
		}

		static constexpr double kFractions[5] {1.0, 0.5, 0.25, 0.125, 0.0625};
		bool improved = false;

		for (double fraction : kFractions) {
			double trial[8] {};

			for (int i = 0; i < 8; ++i) {
				trial[i] = clampVal(x[i] + fraction * step[i], lo[i], hi[i]);
			}

			double w_trial[6] {};
			wrenchVector(trial, &trial[4], com, w_trial);

			double trial_cost = 0.0;

			for (int r = 0; r < 6; ++r) {
				double e = 0.0;

				for (int k = 0; k < 6; ++k) {
					e += weight[r][k] * (w_trial[k] - target[k]);
				}

				trial_cost += e * e;
			}

			for (int i = 0; i < 8; ++i) {
				const double d = trial[i] - trim[i];
				trial_cost += _reg[i] * d * d;
			}

			if (trial_cost < cost - 1e-12) {
				for (int i = 0; i < 8; ++i) {
					x[i] = trial[i];
				}

				improved = true;
				break;
			}
		}

		if (!improved) {
			status_out = SolverStatus::Stalled;
			break;
		}
	}
}

void VectoredQuadAllocator::solveMotors(const double target[6], const double weight[6][6],
					const double matrix[6][4], const double planned[4],
					double x[4], const double lo[4], const double hi[4],
					SolverStatus &status_out, int &iters_out)
{
	double fast_weight[6][6] {};

	for (int r = 0; r < 6; ++r) {
		const double row_scale = (r < 2) ? _tuning.measured_lateral_scale : 1.0;

		for (int c = 0; c < 6; ++c) {
			fast_weight[r][c] = weight[r][c] * row_scale;
		}
	}

	double a[6][4] {};
	double b[6] {};

	for (int r = 0; r < 6; ++r) {
		double b_sum = 0.0;

		for (int k = 0; k < 6; ++k) {
			b_sum += fast_weight[r][k] * target[k];
		}

		b[r] = b_sum;

		for (int c = 0; c < 4; ++c) {
			double a_sum = 0.0;

			for (int k = 0; k < 6; ++k) {
				a_sum += fast_weight[r][k] * matrix[k][c];
			}

			a[r][c] = a_sum;
		}
	}

	const double reg = _tuning.measured_thrust_regularization;
	double hessian[8][8] {};

	for (int i = 0; i < 4; ++i) {
		for (int j = i; j < 4; ++j) {
			double sum = (i == j) ? reg : 0.0;

			for (int r = 0; r < 6; ++r) {
				sum += a[r][i] * a[r][j];
			}

			const double val = sum * _variable_scale[i] * _variable_scale[j];
			hessian[i][j] = val;
			hessian[j][i] = val;
		}
	}

	double lo_scaled[8] {};
	double hi_scaled[8] {};

	for (int i = 0; i < 4; ++i) {
		lo_scaled[i] = lo[i] / _variable_scale[i];
		hi_scaled[i] = hi[i] / _variable_scale[i];
	}

	status_out = SolverStatus::IterationLimit;
	iters_out = 0;

	for (int iteration = 1; iteration <= 5; ++iteration) {
		iters_out = iteration;
		double err[6] {};

		for (int r = 0; r < 6; ++r) {
			double sum = 0.0;

			for (int c = 0; c < 4; ++c) {
				sum += a[r][c] * x[c];
			}

			err[r] = sum - b[r];
		}

		double gradient[8] {};
		double x_scaled[8] {};

		for (int i = 0; i < 4; ++i) {
			double g_sum = 0.0;

			for (int r = 0; r < 6; ++r) {
				g_sum += a[r][i] * err[r];
			}

			gradient[i] = (g_sum + reg * (x[i] - planned[i])) * _variable_scale[i];
			x_scaled[i] = x[i] / _variable_scale[i];
		}

		if (isStationary(4, x_scaled, gradient, hessian, lo_scaled, hi_scaled)) {
			status_out = SolverStatus::Converged;
			break;
		}

		double delta_scaled[8] {};

		if (!boundedStep(4, hessian, gradient, x_scaled, lo_scaled, hi_scaled, delta_scaled)) {
			status_out = SolverStatus::LinearFailure;
			break;
		}

		double step[4] {};

		for (int i = 0; i < 4; ++i) {
			step[i] = delta_scaled[i] * _variable_scale[i];
		}

		if (!isFiniteArray(step, 4)) {
			status_out = SolverStatus::NonfiniteStep;
			break;
		}

		double cost = 0.0;

		for (int r = 0; r < 6; ++r) {
			cost += err[r] * err[r];
		}

		for (int i = 0; i < 4; ++i) {
			const double d = x[i] - planned[i];
			cost += reg * d * d;
		}

		static constexpr double kFractions[4] {1.0, 0.5, 0.25, 0.125};
		bool improved = false;

		for (double fraction : kFractions) {
			double trial[4] {};

			for (int i = 0; i < 4; ++i) {
				trial[i] = clampVal(x[i] + fraction * step[i], lo[i], hi[i]);
			}

			double trial_cost = 0.0;

			for (int r = 0; r < 6; ++r) {
				double e = -b[r];

				for (int c = 0; c < 4; ++c) {
					e += a[r][c] * trial[c];
				}

				trial_cost += e * e;
			}

			for (int i = 0; i < 4; ++i) {
				const double d = trial[i] - planned[i];
				trial_cost += reg * d * d;
			}

			if (trial_cost < cost - 1e-12) {
				for (int i = 0; i < 4; ++i) {
					x[i] = trial[i];
				}

				improved = true;
				break;
			}
		}

		if (!improved) {
			status_out = SolverStatus::Stalled;
			break;
		}
	}
}

void VectoredQuadAllocator::runTrial(const double target[6], const double angles[4], const double com[3],
				     double dt, const double rotation[3][3],
				     const double command_lo[8], const double command_hi[8],
				     AllocationResult &result_out, double plan_out[8])
{
	result_out = AllocationResult{};
	const bool valid = isFiniteArray(target, 6);

	double lo[8] {};
	double hi[8] {};
	double x[8] {};

	for (int i = 0; i < 8; ++i) {
		lo[i] = command_lo[i];
		hi[i] = command_hi[i];
		x[i] = clampVal(_last_plan[i], command_lo[i], command_hi[i]);
	}

	_motor_response.predict(_estimated_thrusts, lo, dt, lo);
	_motor_response.predict(_estimated_thrusts, hi, dt, hi);
	_motor_response.predict(_estimated_thrusts, x, dt, x);

	double lateral = 1.0;

	if (valid) {
		double world_f[3] {};
		mat3Vec3(rotation, target, world_f);
		const double lat_norm = sqrt(world_f[0] * world_f[0] + world_f[1] * world_f[1]);
		lateral = minVal(1.0, _tuning.lateral_force_soft_limit / maxVal(lat_norm, 1.0));
	}

	double weight[6][6] {};
	const double f_weights[3] {lateral, lateral, _tuning.vertical_force_weight};

	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 3; ++c) {
			weight[r][c] = f_weights[r] * rotation[r][c];
		}

		weight[3 + r][3 + r] = _tuning.torque_weights[r];
	}

	SolverStatus joint_status = SolverStatus::InvalidInput;
	SolverStatus motor_status = SolverStatus::Skipped;
	int iterations = 0;
	int motor_iterations = 0;

	if (valid) {
		solveJoint(target, weight, com, x, lo, hi, joint_status, iterations);
	}

	const bool joint_ok = (joint_status == SolverStatus::Converged);

	if (!joint_ok) {
		for (int i = 0; i < 8; ++i) {
			x[i] = clampVal(_previous[i], command_lo[i], command_hi[i]);
		}

		_motor_response.predict(_estimated_thrusts, x, dt, x);
	}

	for (int i = 0; i < 8; ++i) {
		plan_out[i] = x[i];
	}

	if (valid) {
		double mat[6][4] {};
		double deriv[6][4] {};
		effectiveness(angles, com, mat, deriv);
		solveMotors(target, weight, mat, plan_out, x, lo, hi, motor_status, motor_iterations);
	}

	const bool motor_ok = (motor_status == SolverStatus::Converged);

	if (!motor_ok) {
		for (int i = 0; i < 8; ++i) {
			x[i] = clampVal(_previous[i], command_lo[i], command_hi[i]);
		}

		_motor_response.predict(_estimated_thrusts, x, dt, x);
	}

	for (int i = 0; i < 4; ++i) {
		result_out.estimated_thrusts[i] = x[i];
	}

	double predicted[6] {};
	double estimated[6] {};
	wrenchVector(x, &x[4], com, predicted);
	wrenchVector(x, angles, com, estimated);

	double remainder[6] {};

	if (valid) {
		for (int i = 0; i < 6; ++i) {
			remainder[i] = target[i] - estimated[i];
			result_out.planned_residual[i] = target[i] - predicted[i];
		}
	}

	double cmd_thrusts[4] {};
	double plan_thrusts[4] {};
	_motor_response.commandFor(_estimated_thrusts, x, dt, cmd_thrusts);
	_motor_response.commandFor(_estimated_thrusts, plan_out, dt, plan_thrusts);

	for (int i = 0; i < 4; ++i) {
		x[i] = cmd_thrusts[i];
		plan_out[i] = plan_thrusts[i];
	}

	for (int i = 0; i < 8; ++i) {
		x[i] = clampVal(x[i], command_lo[i], command_hi[i]);
		result_out.active_bounds[i] = (fabs(x[i] - command_lo[i]) < 1e-8)
					      || (fabs(x[i] - command_hi[i]) < 1e-8);
	}

	for (int i = 0; i < 4; ++i) {
		result_out.rotor_thrusts[i] = x[i];
		result_out.tilt_angles[i] = x[4 + i];
	}

	for (int i = 0; i < 3; ++i) {
		result_out.predicted_force[i] = predicted[i];
		result_out.predicted_torque[i] = predicted[3 + i];
		result_out.estimated_force[i] = estimated[i];
		result_out.estimated_torque[i] = estimated[3 + i];
		result_out.unallocated_force[i] = remainder[i];
		result_out.unallocated_torque[i] = remainder[3 + i];
	}

	double max_t_rem = 0.0;
	double max_f_rem = 0.0;

	for (int i = 0; i < 3; ++i) {
		max_f_rem = maxVal(max_f_rem, fabs(remainder[i]));
		max_t_rem = maxVal(max_t_rem, fabs(remainder[3 + i]));
	}

	const bool success = joint_ok && motor_ok;
	result_out.torque_achieved = valid && (max_t_rem < 1e-3);
	result_out.saturated = (!valid) || (max_f_rem > 1e-3) || (max_t_rem > 1e-3);
	result_out.success = success;
	result_out.iterations = iterations;
	result_out.motor_iterations = motor_iterations;
	result_out.joint_status = joint_status;
	result_out.motor_status = motor_status;
	result_out.control_status = success
				    ? ControlStatus::Normal
				    : ((motor_ok || _has_valid_output) ? ControlStatus::Degraded : ControlStatus::Unrecoverable);
	result_out.lateral_scale = 1.0;
	result_out.protection_met = true;
	result_out.governor_trials = 0;
}

AllocationResult VectoredQuadAllocator::allocate(const double force_body[3],
		const double torque_body[3],
		const double measured_angles[4],
		const double center_of_mass[3],
		double dt,
		const double body_to_world[3][3],
		const double *protection_tolerance)
{
	AllocationResult result{};

	if (!_configured || !isfinite(dt) || dt <= 0.0
	    || !isFiniteArray(measured_angles, 4) || !isFiniteArray(center_of_mass, 3)) {
		result.success = false;
		result.joint_status = SolverStatus::InvalidInput;
		result.motor_status = SolverStatus::Skipped;
		result.control_status = _has_valid_output ? ControlStatus::Degraded : ControlStatus::Unrecoverable;

		for (int i = 0; i < 4; ++i) {
			result.rotor_thrusts[i] = _previous[i];
			result.tilt_angles[i] = _previous[4 + i];
			result.estimated_thrusts[i] = _estimated_thrusts[i];
		}

		return result;
	}

	for (int r = 0; r < 3; ++r) {
		if (!isFiniteArray(body_to_world[r], 3)) {
			result.success = false;
			result.joint_status = SolverStatus::InvalidInput;
			result.motor_status = SolverStatus::Skipped;
			result.control_status = _has_valid_output ? ControlStatus::Degraded : ControlStatus::Unrecoverable;
			return result;
		}
	}

	bool use_tol = false;

	if (protection_tolerance != nullptr && isFiniteArray(protection_tolerance, 4)
	    && protection_tolerance[0] > 0.0 && protection_tolerance[1] > 0.0
	    && protection_tolerance[2] > 0.0 && protection_tolerance[3] > 0.0) {
		use_tol = true;
	}

	double lo[8] {};
	double hi[8] {};

	for (int i = 0; i < 8; ++i) {
		lo[i] = maxVal(_lower[i], _previous[i] - _slew[i] * dt);
		hi[i] = minVal(_upper[i], _previous[i] + _slew[i] * dt);
	}

	const double target[6] {
		force_body[0], force_body[1], force_body[2],
		torque_body[0], torque_body[1], torque_body[2]
	};

	double plan[8] {};
	runTrial(target, measured_angles, center_of_mass, dt, body_to_world, lo, hi, result, plan);

	int trials = 0;

	auto protectionScore = [&](const AllocationResult &cand) -> double {
		double world_rem[3] {};
		mat3Vec3(body_to_world, cand.unallocated_force, world_rem);
		double s = fabs(world_rem[2]) / protection_tolerance[0];
		s = maxVal(s, fabs(cand.unallocated_torque[0]) / protection_tolerance[1]);
		s = maxVal(s, fabs(cand.unallocated_torque[1]) / protection_tolerance[2]);
		s = maxVal(s, fabs(cand.unallocated_torque[2]) / protection_tolerance[3]);
		return s;
	};

	if (use_tol && isFiniteArray(target, 6)) {
		const double initial_score = protectionScore(result);
		result.protection_met = (initial_score <= 1.0);

		double world[3] {};
		mat3Vec3(body_to_world, target, world);
		const double world_lat_norm = sqrt(world[0] * world[0] + world[1] * world[1]);

		if (!result.protection_met && result.success && world_lat_norm > 1e-6) {
			double low = 0.0;
			double high = 1.0;
			double best_score = initial_score;

			for (int index = 0; index < 5; ++index) {
				const double fraction = (index == 0) ? 0.0 : (0.5 * (low + high));
				const double scaled_world[3] {world[0] * fraction, world[1] * fraction, world[2]};
				double reduced_force[3] {};
				mat3TVec3(body_to_world, scaled_world, reduced_force);
				const double reduced[6] {
					reduced_force[0], reduced_force[1], reduced_force[2],
					target[3], target[4], target[5]
				};

				AllocationResult candidate{};
				double candidate_plan[8] {};
				runTrial(reduced, measured_angles, center_of_mass, dt, body_to_world, lo, hi, candidate, candidate_plan);
				++trials;

				const double score = protectionScore(candidate);
				candidate.protection_met = candidate.success && (score <= 1.0);

				if (candidate.protection_met) {
					low = fraction;

				} else {
					high = fraction;
				}

				if (candidate.success
				    && ((candidate.protection_met && (!result.protection_met || fraction > result.lateral_scale))
					|| (!result.protection_met && score < best_score))) {
					result = candidate;

					for (int i = 0; i < 8; ++i) {
						plan[i] = candidate_plan[i];
					}

					best_score = score;
					result.lateral_scale = fraction;
				}

				if (index == 0) {
					high = 1.0;

					if (!candidate.protection_met) {
						break;
					}
				}
			}

			// Anti-windup must include demand removed by the governor.
			for (int i = 0; i < 3; ++i) {
				result.unallocated_force[i] = target[i] - result.estimated_force[i];
				result.unallocated_torque[i] = target[3 + i] - result.estimated_torque[i];
				result.planned_residual[i] = target[i] - result.predicted_force[i];
				result.planned_residual[3 + i] = target[3 + i] - result.predicted_torque[i];
			}

			if (result.lateral_scale < 1.0) {
				result.saturated = true;
			}
		}
	}

	result.governor_trials = trials;

	for (int i = 0; i < 4; ++i) {
		_previous[i] = result.rotor_thrusts[i];
		_previous[4 + i] = result.tilt_angles[i];
		_estimated_thrusts[i] = result.estimated_thrusts[i];
	}

	if (result.success) {
		for (int i = 0; i < 8; ++i) {
			_last_plan[i] = plan[i];
		}

	} else {
		for (int i = 0; i < 8; ++i) {
			_last_plan[i] = _previous[i];
		}
	}

	if (result.motor_status == SolverStatus::Converged) {
		_has_valid_output = true;
	}

	return result;
}

} // namespace vectored_quad
