/****************************************************************************
 *
 *   Copyright (c) 2026 DroneSim / PX4 Contributors. All rights reserved.
 *
 ****************************************************************************/

#pragma once

#include <control_allocation/actuator_effectiveness/ActuatorEffectiveness.hpp>
#include <control_allocation/control_allocation/VectoredQuadAllocator.hpp>
#include <px4_platform_common/module_params.h>
#include <matrix/matrix/math.hpp>

class ActuatorEffectivenessVectoredQuad : public ModuleParams, public ActuatorEffectiveness
{
public:
	explicit ActuatorEffectivenessVectoredQuad(ModuleParams *parent);
	~ActuatorEffectivenessVectoredQuad() override = default;

	bool getEffectivenessMatrix(Configuration &configuration, EffectivenessUpdateReason external_update) override;

	void getDesiredAllocationMethod(AllocationMethod allocation_method_out[MAX_NUM_MATRICES]) const override
	{
		allocation_method_out[0] = AllocationMethod::SEQUENTIAL_DESATURATION;
	}

	void getNormalizeRPY(bool normalize[MAX_NUM_MATRICES]) const override
	{
		normalize[0] = true;
	}

	const char *name() const override { return "VectoredQuad"; }

	void resetVectoredState();

	float getServoNeutralTrim(int servo_idx) const;

	void stepConventionalZeroServos(float dt);

	/**
	 * Returns true if vectored allocation is healthy/within fault grace window;
	 * returns false if continuous solver failure exceeded 50 ms (caller should fall back to fixed-0deg mixer).
	 */
	bool allocateVectored(const matrix::Vector3f &torque_sp_norm,
			      const matrix::Vector3f &thrust_sp_norm,
			      const matrix::Dcmf &R_body_to_ned,
			      float dt,
			      bool armed,
			      ActuatorVector &actuator_sp_out,
			      matrix::Vector3f &unallocated_torque_norm_out,
			      matrix::Vector3f &unallocated_thrust_norm_out,
			      bool &torque_achieved_out,
			      bool &thrust_achieved_out);

private:
	void updateParams() override;
	void configureAllocator();

	param_t _rotor_px_handles[4] {PARAM_INVALID, PARAM_INVALID, PARAM_INVALID, PARAM_INVALID};
	param_t _rotor_py_handles[4] {PARAM_INVALID, PARAM_INVALID, PARAM_INVALID, PARAM_INVALID};
	param_t _rotor_pz_handles[4] {PARAM_INVALID, PARAM_INVALID, PARAM_INVALID, PARAM_INVALID};
	param_t _rotor_km_handles[4] {PARAM_INVALID, PARAM_INVALID, PARAM_INVALID, PARAM_INVALID};

	float _rotor_pos[4][3] {};
	float _rotor_km[4] {};

	vectored_quad::VectoredQuadAllocator _allocator;
	vectored_quad::ServoAngleEstimator _servo_estimator;
	double _last_cmd_tilts[4] {};
	float _fault_elapsed_s{0.f};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::CA_VEC_MASS>) _param_mass,
		(ParamFloat<px4::params::CA_VEC_T_MAX>) _param_t_max,
		(ParamFloat<px4::params::CA_VEC_THR_POW>) _param_thr_pow,
		(ParamFloat<px4::params::CA_VEC_TILT_MAX>) _param_tilt_max,
		(ParamInt<px4::params::CA_VEC_SRV_REV>) _param_srv_rev,
		(ParamFloat<px4::params::CA_VEC_SRV_TR0>) _param_srv_tr0,
		(ParamFloat<px4::params::CA_VEC_SRV_TR1>) _param_srv_tr1,
		(ParamFloat<px4::params::CA_VEC_SRV_TR2>) _param_srv_tr2,
		(ParamFloat<px4::params::CA_VEC_SRV_TR3>) _param_srv_tr3,
		(ParamFloat<px4::params::CA_VEC_COM_X>) _param_com_x,
		(ParamFloat<px4::params::CA_VEC_COM_Y>) _param_com_y,
		(ParamFloat<px4::params::CA_VEC_COM_Z>) _param_com_z,
		(ParamFloat<px4::params::CA_VEC_TQ_R>) _param_tq_r,
		(ParamFloat<px4::params::CA_VEC_TQ_P>) _param_tq_p,
		(ParamFloat<px4::params::CA_VEC_TQ_Y>) _param_tq_y,
		(ParamFloat<px4::params::CA_VEC_W_Z>) _param_w_z,
		(ParamFloat<px4::params::CA_VEC_W_RP>) _param_w_rp,
		(ParamFloat<px4::params::CA_VEC_W_YAW>) _param_w_yaw,
		(ParamFloat<px4::params::CA_VEC_LAT_LIM>) _param_lat_lim,
		(ParamFloat<px4::params::CA_VEC_T_RATE>) _param_t_rate,
		(ParamFloat<px4::params::CA_VEC_A_RATE>) _param_a_rate,
		(ParamFloat<px4::params::CA_VEC_SRV_RATE>) _param_srv_rate,
		(ParamFloat<px4::params::CA_VEC_SRV_TAU>) _param_srv_tau,
		(ParamFloat<px4::params::CA_VEC_SRV_DLY>) _param_srv_dly,
		(ParamFloat<px4::params::CA_VEC_MOT_RISE>) _param_mot_rise,
		(ParamFloat<px4::params::CA_VEC_MOT_FALL>) _param_mot_fall,
		(ParamInt<px4::params::CA_VEC_FB_MODE>) _param_fb_mode
	)
};
