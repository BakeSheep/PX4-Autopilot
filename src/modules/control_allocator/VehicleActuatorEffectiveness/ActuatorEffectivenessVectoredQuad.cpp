/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 ****************************************************************************/

#include "ActuatorEffectivenessVectoredQuad.hpp"

#include <math.h>
#include <cstdio>
#include <mathlib/math/Functions.hpp>
#include <mathlib/math/Limits.hpp>

using namespace matrix;

namespace
{
constexpr double kGravity = 9.80665;
}

ActuatorEffectivenessVectoredQuad::ActuatorEffectivenessVectoredQuad(ModuleParams *parent)
	: ModuleParams(parent)
{
	for (int i = 0; i < 4; ++i) {
		char buf[17];
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_PX", i);
		_rotor_px_handles[i] = param_find(buf);
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_PY", i);
		_rotor_py_handles[i] = param_find(buf);
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_PZ", i);
		_rotor_pz_handles[i] = param_find(buf);
		snprintf(buf, sizeof(buf), "CA_ROTOR%d_KM", i);
		_rotor_km_handles[i] = param_find(buf);
	}

	updateParams();
}

void ActuatorEffectivenessVectoredQuad::updateParams()
{
	ModuleParams::updateParams();

	// Fallback default Quad-X FRD geometry (Mark4 / X2 scale) if CA_ROTOR*_PX/PY are unset
	static constexpr float kDefaultPos[4][3] {
		{ 0.14f,  0.18f, -0.05f}, // Front-Right (CCW)
		{-0.14f, -0.18f, -0.05f}, // Rear-Left   (CCW)
		{ 0.14f, -0.18f, -0.05f}, // Front-Left  (CW)
		{-0.14f,  0.18f, -0.05f}, // Rear-Right  (CW)
	};
	static constexpr float kDefaultKm[4] {0.0201f, 0.0201f, -0.0201f, -0.0201f};

	for (int i = 0; i < 4; ++i) {
		float px = kDefaultPos[i][0];
		float py = kDefaultPos[i][1];
		float pz = kDefaultPos[i][2];
		float km = kDefaultKm[i];

		if (_rotor_px_handles[i] != PARAM_INVALID) {
			param_get(_rotor_px_handles[i], &px);
		}

		if (_rotor_py_handles[i] != PARAM_INVALID) {
			param_get(_rotor_py_handles[i], &py);
		}

		if (_rotor_pz_handles[i] != PARAM_INVALID) {
			param_get(_rotor_pz_handles[i], &pz);
		}

		if (_rotor_km_handles[i] != PARAM_INVALID) {
			param_get(_rotor_km_handles[i], &km);
		}

		if (!PX4_ISFINITE(px) || !PX4_ISFINITE(py) || (px * px + py * py < 1e-6f)) {
			px = kDefaultPos[i][0];
			py = kDefaultPos[i][1];
		}

		if (!PX4_ISFINITE(pz)) {
			pz = kDefaultPos[i][2];
		}

		if (!PX4_ISFINITE(km)) {
			km = kDefaultKm[i];
		}

		_rotor_pos[i][0] = px;
		_rotor_pos[i][1] = py;
		_rotor_pos[i][2] = pz;
		_rotor_km[i] = km;
	}

	configureAllocator();
}

void ActuatorEffectivenessVectoredQuad::configureAllocator()
{
	vectored_quad::RotorGeometry geom{};
	const double t_max = math::max(static_cast<double>(_param_t_max.get()), 1.0);
	const double tilt_lim_rad = static_cast<double>(math::radians(math::constrain(_param_tilt_max.get(), 5.f, 60.f)));

	for (int i = 0; i < 4; ++i) {
		geom.positions[i][0] = _rotor_pos[i][0];
		geom.positions[i][1] = _rotor_pos[i][1];
		geom.positions[i][2] = _rotor_pos[i][2];

		// Outward radial arm hinge axis in the body XY plane
		const double arm_norm = hypot(geom.positions[i][0], geom.positions[i][1]);
		geom.axes[i][0] = geom.positions[i][0] / arm_norm;
		geom.axes[i][1] = geom.positions[i][1] / arm_norm;
		geom.axes[i][2] = 0.0;

		// PX4 CA_ROTOR*_KM > 0 means CCW rotor (CW / +Z_FRD reaction torque).
		// With nominal_thrust_dir = [0, 0, -1], reaction * T * d = +km * T along +Z_FRD => reaction = -km.
		geom.reaction[i] = -static_cast<double>(_rotor_km[i]);
		geom.thrust_max[i] = t_max;
		geom.tilt_min[i] = -tilt_lim_rad;
		geom.tilt_max[i] =  tilt_lim_rad;
	}

	geom.nominal_thrust_dir[0] = 0.0;
	geom.nominal_thrust_dir[1] = 0.0;
	geom.nominal_thrust_dir[2] = -1.0; // PX4 FRD upward thrust

	vectored_quad::AllocationTuning tuning{};
	tuning.vertical_force_weight = math::max(static_cast<double>(_param_w_z.get()), 1.0);
	const double w_rp = math::max(static_cast<double>(_param_w_rp.get()), 1.0);
	tuning.torque_weights[0] = w_rp;
	tuning.torque_weights[1] = w_rp;
	tuning.torque_weights[2] = math::max(static_cast<double>(_param_w_yaw.get()), 1.0);
	tuning.lateral_force_soft_limit = math::max(static_cast<double>(_param_lat_lim.get()), 1.0);
	tuning.thrust_rate_n_s = math::max(static_cast<double>(_param_t_rate.get()), 20.0);
	tuning.tilt_rate_deg_s = math::max(static_cast<double>(_param_a_rate.get()), 30.0);

	vectored_quad::MotorResponse motor_resp{};
	motor_resp.rise_s = math::max(static_cast<double>(_param_mot_rise.get()), 0.0);
	motor_resp.fall_s = math::max(static_cast<double>(_param_mot_fall.get()), 0.0);

	_allocator.configure(geom, tuning, motor_resp);

	const double srv_rate_rad = static_cast<double>(math::radians(math::max(_param_srv_rate.get(), 30.f)));
	_servo_estimator.configure(srv_rate_rad,
				   math::max(static_cast<double>(_param_srv_tau.get()), 0.0),
				   math::max(static_cast<double>(_param_srv_dly.get()), 0.0));
}

bool ActuatorEffectivenessVectoredQuad::getEffectivenessMatrix(Configuration &configuration,
		EffectivenessUpdateReason external_update)
{
	if (external_update == EffectivenessUpdateReason::NO_EXTERNAL_UPDATE) {
		return false;
	}

	// Register 4 motors (scaled by t_max so Roll/Pitch/Yaw/ThrustZ all exceed PX4's 0.05 row threshold
	// for stock ControlAllocationSequentialDesaturation conventional fallback) + 4 tilt servos.
	const float ct = math::max(_param_t_max.get(), 1.f);

	for (int i = 0; i < 4; ++i) {
		const Vector3f pos(_rotor_pos[i][0], _rotor_pos[i][1], _rotor_pos[i][2]);
		const Vector3f thrust(0.f, 0.f, -ct);
		const Vector3f torque = pos.cross(thrust) + Vector3f(0.f, 0.f, _rotor_km[i] * ct);
		configuration.addActuator(ActuatorType::MOTORS, torque, thrust);
	}

	const float tilt_max_deg = math::constrain(_param_tilt_max.get(), 5.f, 60.f);
	const float trims_deg[4] {_param_srv_tr0.get(), _param_srv_tr1.get(), _param_srv_tr2.get(), _param_srv_tr3.get()};

	for (int i = 0; i < 4; ++i) {
		const int idx = configuration.addActuator(ActuatorType::SERVOS, Vector3f{}, Vector3f{});

		if (idx >= 0) {
			configuration.trim[0](idx) = math::constrain(trims_deg[i] / tilt_max_deg, -1.f, 1.f);
		}
	}

	return true;
}

void ActuatorEffectivenessVectoredQuad::resetVectoredState()
{
	_allocator.reset();
	_servo_estimator.reset();

	for (int i = 0; i < 4; ++i) {
		_last_cmd_tilts[i] = 0.0;
	}

	_fault_elapsed_s = 0.f;
}

float ActuatorEffectivenessVectoredQuad::getServoNeutralTrim(int servo_idx) const
{
	if (servo_idx < 0 || servo_idx >= 4) {
		return 0.f;
	}

	const float tilt_max_deg = math::constrain(_param_tilt_max.get(), 5.f, 60.f);
	const float trims_deg[4] {_param_srv_tr0.get(), _param_srv_tr1.get(), _param_srv_tr2.get(), _param_srv_tr3.get()};
	return math::constrain(trims_deg[servo_idx] / tilt_max_deg, -1.f, 1.f);
}

void ActuatorEffectivenessVectoredQuad::stepConventionalZeroServos(float dt)
{
	_allocator.reset();
	_fault_elapsed_s = 0.f;
	static constexpr double kZero[4] {0.0, 0.0, 0.0, 0.0};
	double unused[4] {};
	_servo_estimator.update(kZero, math::constrain(static_cast<double>(dt), 0.0005, 0.02), unused);

	for (int i = 0; i < 4; ++i) {
		_last_cmd_tilts[i] = 0.0;
	}
}

bool ActuatorEffectivenessVectoredQuad::allocateVectored(const Vector3f &torque_sp_norm,
		const Vector3f &thrust_sp_norm,
		const Dcmf &R_body_to_ned,
		float dt,
		bool armed,
		ActuatorVector &actuator_sp_out,
		Vector3f &unallocated_torque_norm_out,
		Vector3f &unallocated_thrust_norm_out,
		bool &torque_achieved_out,
		bool &thrust_achieved_out)
{
	const float tilt_max_deg = math::constrain(_param_tilt_max.get(), 5.f, 60.f);
	const double tilt_max_rad = static_cast<double>(math::radians(tilt_max_deg));
	const float trims_deg[4] {_param_srv_tr0.get(), _param_srv_tr1.get(), _param_srv_tr2.get(), _param_srv_tr3.get()};
	const int32_t rev_mask = _param_srv_rev.get();

	actuator_sp_out.setZero();

	if (!armed) {
		resetVectoredState();

		for (int i = 0; i < 4; ++i) {
			actuator_sp_out(i) = NAN; // disarmed motors
			actuator_sp_out(4 + i) = math::constrain(trims_deg[i] / tilt_max_deg, -1.f, 1.f);
		}

		unallocated_torque_norm_out.setZero();
		unallocated_thrust_norm_out.setZero();
		torque_achieved_out = true;
		thrust_achieved_out = true;
		return true;
	}

	const double t_max = math::max(static_cast<double>(_param_t_max.get()), 1.0);
	const double f_scale = 4.0 * t_max;
	const double tq_scale[3] {
		math::max(static_cast<double>(_param_tq_r.get()), 0.1),
		math::max(static_cast<double>(_param_tq_p.get()), 0.1),
		math::max(static_cast<double>(_param_tq_y.get()), 0.05)
	};

	const double force_body[3] {
		static_cast<double>(thrust_sp_norm(0)) * f_scale,
		static_cast<double>(thrust_sp_norm(1)) * f_scale,
		static_cast<double>(thrust_sp_norm(2)) * f_scale
	};
	const double torque_body[3] {
		static_cast<double>(torque_sp_norm(0)) * tq_scale[0],
		static_cast<double>(torque_sp_norm(1)) * tq_scale[1],
		static_cast<double>(torque_sp_norm(2)) * tq_scale[2]
	};

	// Update physical tilt angle estimate (mode 0: built-in servo dynamics estimator)
	double measured_angles[4] {};
	const double dt_clamped = math::constrain(static_cast<double>(dt), 0.0005, 0.02);
	_servo_estimator.update(_last_cmd_tilts, dt_clamped, measured_angles);

	const double com[3] {
		static_cast<double>(_param_com_x.get()),
		static_cast<double>(_param_com_y.get()),
		static_cast<double>(_param_com_z.get())
	};

	double R[3][3] {};

	for (int r = 0; r < 3; ++r) {
		for (int c = 0; c < 3; ++c) {
			R[r][c] = static_cast<double>(R_body_to_ned(r, c));
		}
	}

	const double mass = math::max(static_cast<double>(_param_mass.get()), 0.2);
	const double prot_tol[4] {mass * kGravity * 0.02, 0.02, 0.02, 0.01};

	const auto res = _allocator.allocate(force_body, torque_body, measured_angles, com, dt_clamped, R, prot_tol);

	if (res.success) {
		_fault_elapsed_s = 0.f;

	} else {
		_fault_elapsed_s += dt;

		if (_fault_elapsed_s > 0.05f || res.control_status == vectored_quad::ControlStatus::Unrecoverable) {
			// Continuous solver failure exceeded 50 ms grace period -> fall back to fixed-0deg conventional mixer
			stepConventionalZeroServos(dt);
			return false;
		}
	}

	const double inv_pow = 1.0 / math::constrain(static_cast<double>(_param_thr_pow.get()), 0.5, 3.0);

	for (int i = 0; i < 4; ++i) {
		const double thr_norm = math::constrain(res.rotor_thrusts[i] / t_max, 0.0, 1.0);
		actuator_sp_out(i) = static_cast<float>((fabs(inv_pow - 1.0) < 1e-6) ? thr_norm : pow(thr_norm, inv_pow));

		_last_cmd_tilts[i] = res.tilt_angles[i];
		const double sign = (rev_mask & (1 << i)) ? -1.0 : 1.0;
		const double trim_rad = static_cast<double>(math::radians(trims_deg[i]));
		const double servo_norm = (sign * res.tilt_angles[i] + trim_rad) / tilt_max_rad;
		actuator_sp_out(4 + i) = static_cast<float>(math::constrain(servo_norm, -1.0, 1.0));
	}

	for (int c = 0; c < 3; ++c) {
		unallocated_torque_norm_out(c) = static_cast<float>(res.unallocated_torque[c] / tq_scale[c]);
		unallocated_thrust_norm_out(c) = static_cast<float>(res.unallocated_force[c] / f_scale);
	}

	torque_achieved_out = res.torque_achieved;
	thrust_achieved_out = (unallocated_thrust_norm_out.norm_squared() < 1e-6f);
	return true;
}
