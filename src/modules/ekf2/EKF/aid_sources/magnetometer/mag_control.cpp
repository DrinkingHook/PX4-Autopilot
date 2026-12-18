/****************************************************************************
 *
 *   Copyright (c) 2019-2023 PX4 Development Team. All rights reserved.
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

/**
 * @file mag_control.cpp
 * Control functions for ekf magnetic field fusion
 */

#include "ekf.h"
#include <mathlib/mathlib.h>

#include <lib/world_magnetic_model/geo_mag_declination.h>

#include <ekf_derivation/generated/compute_mag_innov_innov_var_and_hx.h>

void Ekf::controlMagFusion(const imuSample &imu_sample)
{
	static constexpr const char *AID_SRC_NAME = "mag";
	estimator_aid_source3d_s &aid_src = _aid_src_mag;

	// reset the flight alignment flag so that the mag fields will be
	//  re-initialised next time we achieve flight altitude
	// 翻译：重置飞行对准标志，以便下次达到飞行高度时重新初始化磁场
	if (!_control_status_prev.flags.in_air && _control_status.flags.in_air) {
		_control_status.flags.mag_aligned_in_flight = false;
	}

	_fc.mag.available = _params.ekf2_mag_type != static_cast<int32_t>(MagFuseType::NONE);

	if (!_fc.mag.intended()) {
		stopMagFusion();
		return;
	}

	magSample mag_sample;

	if (_mag_buffer && _mag_buffer->pop_first_older_than(imu_sample.time_us, &mag_sample)) {

		if (mag_sample.reset || (_mag_counter == 0)) {
			// sensor or calibration has changed, reset low pass filter
			// 翻译：传感器或校准已更改，重置低通滤波器
			_control_status.flags.mag_fault = false;

			_state.mag_B.zero();
			resetMagBiasCov();

			stopMagFusion();

			_mag_lpf.reset(mag_sample.mag);
			_mag_lpf_time_last_us = mag_sample.time_us;
			_mag_counter = 1;

			if (!_control_status.flags.in_air && !_control_status.flags.yaw_manual) {
				// Assume that a reset on the ground is caused by a change in mag calibration
				// Clear alignment to force a clean reset
				// 翻译：假设地面重置是由磁校准更改引起的，清除对准以强制执行干净的重置
				_control_status.flags.yaw_align = false;
			}

		} else {
			// the filter runs once per magnetometer sample, not once per EKF update
			_mag_lpf.update(mag_sample.mag, mag_sample.time_us - _mag_lpf_time_last_us);
			_mag_lpf_time_last_us = mag_sample.time_us;
			_mag_counter++;
		}

		// check for WMM update periodically or if global origin has changed
		// 翻译：检查WMM更新是否定期发生或如果全球原点已更改
		bool wmm_updated = false;

		if (global_origin().isInitialized()) {

			bool origin_newer_than_last_mag = (global_origin().getProjectionReferenceTimestamp() > aid_src.time_last_fuse);

			if (global_origin_valid()
			    && (origin_newer_than_last_mag || (isLocalHorizontalPositionValid() && isTimedOut(_wmm_mag_time_last_checked, 10e6)))
			   ) {
				if (updateWorldMagneticModel(_gpos.latitude_deg(), _gpos.longitude_deg())) {
					wmm_updated = true;
				}

				_wmm_mag_time_last_checked = _time_delayed_us;

			} else if (origin_newer_than_last_mag) {
				// use global origin to update WMM
				// 翻译：使用全球原点更新WMM
				if (updateWorldMagneticModel(global_origin().getProjectionReferenceLat(),
							     global_origin().getProjectionReferenceLon())
				   ) {
					wmm_updated = true;
				}
			}
		}

		// if enabled, use knowledge of theoretical magnetic field vector to calculate a synthetic magnetomter Z component value.
		// this is useful if there is a lot of interference on the sensor measurement.
		// 翻译：如果启用此功能，则利用理论磁场矢量信息计算合成磁力计 Z 分量值。当传感器测量受到大量干扰时，此功能非常有用
		if (_params.ekf2_synt_mag_z && (_params.ekf2_decl_type & GeoDeclinationMask::USE_GEO_DECL)
		    && (_wmm_earth_field_gauss.isAllFinite() && _wmm_earth_field_gauss.longerThan(0.f))
		   ) {
			mag_sample.mag(2) = calculate_synthetic_mag_z_measurement(mag_sample.mag, _wmm_earth_field_gauss);

			_control_status.flags.synthetic_mag_z = true;

		} else {
			_control_status.flags.synthetic_mag_z = false;
		}

		// reset flags
		_fault_status.flags.bad_mag_x = false;
		_fault_status.flags.bad_mag_y = false;
		_fault_status.flags.bad_mag_z = false;

		// XYZ Measurement uncertainty. Need to consider timing errors for fast rotations
		// 翻译：磁力计测量的不确定性。需要考虑快速旋转时的时间误差
		const float R_MAG = math::max(sq(_params.ekf2_mag_noise), sq(0.01f));

		// calculate intermediate variables used for X axis innovation variance, observation Jacobians and Kalman gains
		// 翻译：计算用于X轴创新方差、观测雅可比矩阵和卡尔曼增益的中间变量
		Vector3f mag_innov;
		Vector3f innov_var;

		VectorState H; // Observation jacobian
		sym::ComputeMagInnovInnovVarAndHx(_state.vector(), P, mag_sample.mag, R_MAG, FLT_EPSILON, &mag_innov, &innov_var, &H);

		updateAidSourceStatus(aid_src,
				      mag_sample.time_us,                      // sample timestamp
				      mag_sample.mag,                          // observation
				      Vector3f(R_MAG, R_MAG, R_MAG),           // observation variance
				      mag_innov,                               // innovation
				      innov_var,                               // innovation variance
				      math::max(_params.ekf2_mag_gate, 1.f)); // innovation gate

		// determine if we should use mag fusion
		bool continuing_conditions_passing = ((_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::INIT))
						      || (_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::AUTO))
						      || (_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::HEADING)))
						     && _control_status.flags.tilt_align
						     && (_control_status.flags.yaw_align || (!_control_status.flags.ev_yaw && !_control_status.flags.yaw_align))
						     && mag_sample.mag.longerThan(0.f)
						     && mag_sample.mag.isAllFinite();

		// 初始条件通过
		const bool starting_conditions_passing = continuing_conditions_passing
				&& checkMagField(mag_sample.mag)
				&& (_mag_counter > 3) // wait until we have more than a few samples through the filter
				&& (_control_status.flags.yaw_align == _control_status_prev.flags.yaw_align) // no yaw alignment change this frame
				&& (_state_reset_status.reset_count.quat ==
				    _state_reset_count_prev.quat) // don't allow starting on same frame as yaw reset
				&& isNewestSampleRecent(_time_last_mag_buffer_push, MAG_MAX_INTERVAL);

		checkMagHeadingConsistency(mag_sample);

		// 恢复健康后磁性故障清除
		if (_control_status.flags.mag_fault && _control_status.flags.mag_heading_consistent
		    && _control_status.flags.mag
		    && isTimedOut(_time_last_heading_fuse, _params.reset_timeout_max)) {
			_control_status.flags.mag_fault = false;
		}

		const bool no_ne_aiding_or_not_moving = !isNorthEastAidingActive() || _control_status.flags.vehicle_at_rest;

		{

			const bool mag_consistent_or_no_ne_aiding = _control_status.flags.mag_heading_consistent || !isNorthEastAidingActive();
			const bool common_conditions_passing = _control_status.flags.mag
							       && ((_control_status.flags.yaw_align && mag_consistent_or_no_ne_aiding)
									       || (!_control_status.flags.ev_yaw && !_control_status.flags.yaw_align))
							       && !_control_status.flags.mag_fault
							       && !_control_status.flags.mag_field_disturbed
							       && !_control_status.flags.ev_yaw
							       && !_control_status.flags.gnss_yaw
							       && (!_control_status.flags.yaw_manual || _control_status.flags.mag_aligned_in_flight)
							       && !_control_status.flags.constant_pos;

			_control_status.flags.mag_3D = common_conditions_passing
						       && (_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::AUTO))
						       && _control_status.flags.mag_aligned_in_flight;

			_control_status.flags.mag_hdg = common_conditions_passing
							&& ((_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::HEADING))
							    || (_params.ekf2_mag_type == static_cast<int32_t>(MagFuseType::AUTO) && !_control_status.flags.mag_3D));

			// if we are using 3-axis magnetometer fusion, but without external NE aiding,
			// then the declination must be fused as an observation to prevent long term heading drift
			// 翻译：若使用三轴磁力计融合但没有外部 NE（北-东）辅助，则必须将磁偏角作为观测值进行融合，以防止出现长期的航向漂移
			_control_status.flags.mag_dec = _control_status.flags.mag && no_ne_aiding_or_not_moving;
		}

		if (_control_status.flags.mag_3D && !_control_status_prev.flags.mag_3D) {
			ECL_INFO("starting mag 3D fusion");

		} else if (!_control_status.flags.mag_3D && _control_status_prev.flags.mag_3D) {
			ECL_INFO("stopping mag 3D fusion");
		}

		if (_control_status.flags.mag) {

			// 持续条件通过 && 滤波器偏航对准已完成
			if (continuing_conditions_passing && _control_status.flags.yaw_align) {

				if (isMagInFlightAlignmentRequired() && (_control_status.flags.mag_hdg || _control_status.flags.mag_3D
						|| _control_status.flags.yaw_manual)) {
					ECL_INFO("%s in-flight alignment", AID_SRC_NAME);
					// Keep the heading: at launch, onboard sources can disturb the field. The mag states
					// absorb the error, which declination fusion or North-East aiding corrects over time.
					resetMagStates(_mag_lpf.getState(), false);

					// record the start time for the magnetic field alignment
					// 翻译：记录磁场对准的启动时间
					_control_status.flags.mag_aligned_in_flight = true;
					_flt_mag_align_start_time = _time_delayed_us;
					aid_src.time_last_fuse = imu_sample.time_us;

					// wmm_updated && 没有东北辅助或者车辆没有移动

				} else if (wmm_updated && no_ne_aiding_or_not_moving) {
					const bool reset_heading = isHeadingResetToMagAllowed();
					resetMagStates(_mag_lpf.getState(), reset_heading);
					aid_src.time_last_fuse = imu_sample.time_us;

				} else {
					// The normal sequence is to fuse the magnetometer data first before fusing
					// declination angle at a higher uncertainty to allow some learning of
					// declination angle over time.
					// 翻译：通常的顺序是先融合磁力计数据，然后再融合磁偏角，磁偏角的不确定度较高，以便随着时间的推移学习磁偏角
					const bool update_all_states = _control_status.flags.mag_3D || _control_status.flags.mag_hdg;
					const bool update_tilt = _control_status.flags.mag_3D;

					if (fuseMag(R_MAG, H, aid_src, update_all_states, update_tilt)) {
						updateMagBiasObservability();
					}

					// the innovation variance contribution from the state covariances is negative which means the covariance matrix is badly conditioned
					// 翻译：状态协方差的创新方差贡献为负，这意味着协方差矩阵条件数较差
					if (update_all_states && update_tilt) {
						_fault_status.flags.bad_mag_x = (aid_src.innovation_variance[0] < aid_src.observation_variance[0]);
						_fault_status.flags.bad_mag_y = (aid_src.innovation_variance[1] < aid_src.observation_variance[1]);
						_fault_status.flags.bad_mag_z = (aid_src.innovation_variance[2] < aid_src.observation_variance[2]);
					}

					if (_control_status.flags.mag_dec) {

						// observation variance (rad**2)
						const float R_DECL = sq(0.5f);

						if ((_params.ekf2_decl_type & GeoDeclinationMask::USE_GEO_DECL)
						    && PX4_ISFINITE(_wmm_declination_rad)
						   ) {
							// using declination from the world magnetic model
							fuseDeclination(_wmm_declination_rad, R_DECL, update_all_states, update_tilt);

						} else if ((_params.ekf2_decl_type & GeoDeclinationMask::SAVE_GEO_DECL)
							   && PX4_ISFINITE(_params.ekf2_mag_decl) && (fabsf(_params.ekf2_mag_decl) > 0.f)
							  ) {
							// using previously saved declination
							// 翻译：使用先前保存的磁偏角
							fuseDeclination(math::radians(_params.ekf2_mag_decl), R_DECL, update_all_states, update_tilt);

						} else {
							// if there is no aiding coming from an inertial frame we need to fuse some declination
							// even if we don't know the value, it's better to fuse 0 than nothing
							// 翻译：如果没有来自惯性系的辅助，我们需要融合一些磁偏角，即使我们不知道具体值，融合 0 也比什么都不融合要好
							float declination_rad = 0.f;
							fuseDeclination(declination_rad, R_DECL);
						}
					}
				}

				// 融合失败
				const bool is_fusion_failing = isTimedOut(aid_src.time_last_fuse, _params.reset_timeout_max);

				if (is_fusion_failing) {
					if (no_ne_aiding_or_not_moving) {
						ECL_WARN("%s fusion failing, resetting", AID_SRC_NAME);
						// Keep the heading: a field rejected for this long is more likely disturbed
						// than the heading wrong, and a wrong heading is recovered by yawing
						resetMagStates(_mag_lpf.getState(), false);
						aid_src.time_last_fuse = imu_sample.time_us;

					} else {
						ECL_WARN("stopping %s, fusion failing", AID_SRC_NAME);
						stopMagFusion();
					}
				}

			} else {
				// Stop fusion but do not declare it faulty
				// 翻译：停止融合，但不声明其失败
				ECL_DEBUG("stopping %s fusion, continuing conditions no longer passing", AID_SRC_NAME);
				stopMagFusion();
			}

		} else {
			// 初始条件通过
			if (starting_conditions_passing) {

				// activate fusion, reset mag states and initialize variance if first init or in flight reset
				// 翻译：激活融合，重置磁场状态，并在首次初始化或飞行中重置时初始化方差
				if (!_control_status.flags.yaw_align
				    || wmm_updated
				    || !_state.mag_I.longerThan(0.f)
				    || (getStateVariance<State::mag_I>().min() < kMagVarianceMin)
				    || (getStateVariance<State::mag_B>().min() < kMagVarianceMin)
				   ) {
					ECL_INFO("starting %s fusion, resetting states", AID_SRC_NAME);

					bool reset_heading = !_control_status.flags.yaw_align;

					resetMagStates(_mag_lpf.getState(), reset_heading);
					aid_src.time_last_fuse = imu_sample.time_us;

					if (reset_heading) {
						_control_status.flags.yaw_align = true;
						resetAidSourceStatusZeroInnovation(aid_src);
					}

					_control_status.flags.mag = true;

				} else {
					if (fuseMag(R_MAG, H, aid_src)) {
						ECL_INFO("starting %s fusion", AID_SRC_NAME);
						_control_status.flags.mag = true;
					}
				}
			}
		}

	} else if (!isNewestSampleRecent(_time_last_mag_buffer_push, 2 * MAG_MAX_INTERVAL)) {
		// No data anymore. Stop until it comes back.
		// 翻译：没有数据了。停止直到数据恢复。
		stopMagFusion();
	}
}

void Ekf::stopMagFusion()
{
	if (_control_status.flags.mag) {
		ECL_INFO("stopping mag fusion");

		resetMagEarthCov();
		resetMagBiasCov();

		if (_control_status.flags.yaw_align && (_control_status.flags.mag_3D || _control_status.flags.mag_hdg)) {
			// Before takeoff, we do not want to continue to rely on a heading that came from the mag,
			// unless yaw is observable through North-East aiding or was set manually
			if (!_control_status.flags.in_air && !isNorthEastAidingActive() && !_control_status.flags.yaw_manual) {
				_control_status.flags.yaw_align = false;
			}
		}

		_control_status.flags.mag = false;
		_control_status.flags.mag_dec = false;

		if (_control_status.flags.mag_3D) {
			ECL_INFO("stopping mag 3D fusion");
			_control_status.flags.mag_3D = false;
		}

		if (_control_status.flags.mag_hdg) {
			ECL_INFO("stopping mag heading fusion");
			_control_status.flags.mag_hdg = false;
			_fault_status.flags.bad_hdg = false;
		}

		_control_status.flags.mag_aligned_in_flight = false;

		_fault_status.flags.bad_mag_x = false;
		_fault_status.flags.bad_mag_y = false;
		_fault_status.flags.bad_mag_z = false;

		_fault_status.flags.bad_mag_decl = false;
	}
}

void Ekf::updateMagBiasObservability()
{
	// Yawing separates the body-fixed bias from the earth field
	static constexpr float heading_change_min = math::radians(90.f);
	const float heading_change = wrap_pi(getEulerYaw(_R_to_earth) - _mag_bias_reset_heading);

	if (fabsf(heading_change) > heading_change_min) {
		_mag_bias_observable = true;
	}
}

bool Ekf::isMagInFlightAlignmentRequired() const
{
#if defined(CONFIG_EKF2_TERRAIN)

	// Re-align the mag field states once away from ground level magnetic interference
	// learned before takeoff
	if (_control_status.flags.in_air && _control_status.flags.yaw_align && !_control_status.flags.mag_aligned_in_flight) {
		static constexpr float mag_anomalies_max_hagl = 1.5f;
		const bool above_mag_anomalies = (getTerrainVPos() + _gpos.altitude()) > mag_anomalies_max_hagl;
		return above_mag_anomalies;
	}

#endif // CONFIG_EKF2_TERRAIN

	return false;
}

bool Ekf::isHeadingResetToMagAllowed() const
{
	return (_control_status.flags.mag_hdg || _control_status.flags.mag_3D)
	       && !_control_status.flags.in_air // a heading jump is only harmless on the ground
	       && !_control_status.flags.yaw_manual; // do not override manual reset
}

void Ekf::resetMagStates(const Vector3f &mag, bool reset_heading)
{
	// reinit mag states
	const Vector3f mag_I_before_reset = _state.mag_I;
	const Vector3f mag_B_before_reset = _state.mag_B;

	static constexpr float kMagEarthMinGauss = 0.01f; // minimum difference in mag earth field strength for reset (Gauss)

	// if world magnetic model (inclination, declination, strength) available then use it to reset mag states
	// 翻译：如果世界磁力场模型（倾角、磁偏角、强度）可用，则使用它来重置磁力计状态
	if (_wmm_earth_field_gauss.longerThan(0.f) && _wmm_earth_field_gauss.isAllFinite()) {
		// use expected earth field to reset states

		// mag_I: reset, skipped if negligible change in state
		const Vector3f mag_I = _wmm_earth_field_gauss;

		if ((_state.mag_I - mag_I).longerThan(kMagEarthMinGauss)) {
			_state.mag_I = mag_I;
			resetMagEarthCov();
		}

		if (!reset_heading && _control_status.flags.yaw_align) {
			// trust the heading: attribute the field error to the body
			const Dcmf R_to_body = quatToInverseRotMat(_state.quat_nominal);
			_state.mag_B = mag - (R_to_body * _state.mag_I);
			resetMagBiasCov();

		} else {
			_state.mag_B.zero();
			resetMagBiasCov();
		}

		if (reset_heading) {
			resetMagHeading(mag);
		}

	} else {
		// mag_B: reset
		_state.mag_B.zero();
		resetMagBiasCov();

		// Use the magnetometer measurement to reset the heading
		if (reset_heading) {
			resetMagHeading(mag);
		}

		// mag_I: use the last magnetometer measurement to reset the field states
		const Vector3f mag_I = _R_to_earth * mag;

		if ((_state.mag_I - mag_I).longerThan(kMagEarthMinGauss)) {
			_state.mag_I = mag_I;
			resetMagEarthCov();
		}
	}

	if ((_state.mag_I - mag_I_before_reset).longerThan(0.f)) {
		ECL_INFO("resetting mag I [%.3f, %.3f, %.3f] -> [%.3f, %.3f, %.3f]",
			 (double)mag_I_before_reset(0), (double)mag_I_before_reset(1), (double)mag_I_before_reset(2),
			 (double)_state.mag_I(0), (double)_state.mag_I(1), (double)_state.mag_I(2));
	}

	if ((_state.mag_B - mag_B_before_reset).longerThan(0.f)) {
		ECL_INFO("resetting mag B [%.3f, %.3f, %.3f] -> [%.3f, %.3f, %.3f]",
			 (double)mag_B_before_reset(0), (double)mag_B_before_reset(1), (double)mag_B_before_reset(2),
			 (double)_state.mag_B(0), (double)_state.mag_B(1), (double)_state.mag_B(2));
	}
}

/**
 * @brief 检查磁力计的航向一致性
 * @param mag_sample 磁力计样本
 */
void Ekf::checkMagHeadingConsistency(const magSample &mag_sample)
{
	// use mag bias if variance good
	// 翻译：如果方差良好，则使用磁偏置
	Vector3f mag_bias{0.f, 0.f, 0.f};
	const Vector3f mag_bias_var = getMagBiasVariance();

	if ((mag_bias_var.min() > 0.f) && (mag_bias_var.max() <= sq(_params.ekf2_mag_noise))) {
		mag_bias = _state.mag_B;
	}

	// calculate mag heading
	// Rotate the measurements into earth frame using the zero yaw angle
	// 翻译：计算磁力计航向
	// 	使用零偏航角将测量值旋转到地球框架中
	const Dcmf R_to_earth = updateYawInRotMat(0.f, _R_to_earth);

	// the angle of the projection onto the horizontal gives the yaw angle
	// calculate the yaw innovation and wrap to the interval between +-pi
	// 翻译：投影到水平面上的角度即为偏航角，计算偏航角创新值并将其包络到±π区间内
	const Vector3f mag_earth_pred = R_to_earth * (mag_sample.mag - mag_bias);
	const float declination = getMagDeclination();
	const float measured_hdg = -atan2f(mag_earth_pred(1), mag_earth_pred(0)) + declination;
	float innovation = wrap_pi(getEulerYaw(_R_to_earth) - measured_hdg);

	if (_control_status.flags.yaw_align) {
		_mag_heading_innov_lpf.update(innovation);

	} else {
		innovation = 0.f;
		_mag_heading_innov_lpf.reset(innovation);
	}

	if ((fabsf(_mag_heading_innov_lpf.getState()) < _params.ekf2_head_noise) && (fabsf(innovation) < _params.ekf2_head_noise)) {
		// Check if there has been enough change in horizontal velocity to make yaw observable
		// 翻译：检查水平速度是否发生了足够的变化，以使偏航角可观察到

		if (isNorthEastAidingActive() && (_accel_horiz_lpf.getState().longerThan(_params.ekf2_mag_acclim))) {
			// yaw angle must be observable to consider consistency
			// 翻译：偏航角必须可观察到才能考虑一致性
			_control_status.flags.mag_heading_consistent = true;
		}

	} else {
		_control_status.flags.mag_heading_consistent = false;
	}
}

bool Ekf::checkMagField(const Vector3f &mag_sample)
{
	_control_status.flags.mag_field_disturbed = false;

	if (_params.ekf2_mag_check == 0) {
		// skip all checks
		return true;
	}

	bool is_check_failing = false;
	_mag_strength = mag_sample.length();

	if (_params.ekf2_mag_check & static_cast<int32_t>(MagCheckMask::STRENGTH)) {
		if (PX4_ISFINITE(_wmm_field_strength_gauss)) {
			if (!isMeasuredMatchingExpected(_mag_strength, _wmm_field_strength_gauss, _params.ekf2_mag_chk_str)) {
				_control_status.flags.mag_field_disturbed = true;
				is_check_failing = true;
			}

		} else if (_params.ekf2_mag_check & static_cast<int32_t>(MagCheckMask::FORCE_WMM)) {
			is_check_failing = true;

		} else {
			constexpr float average_earth_mag_field_strength = 0.45f; // Gauss
			constexpr float average_earth_mag_gate_size = 0.40f; // +/- Gauss

			if (!isMeasuredMatchingExpected(mag_sample.length(), average_earth_mag_field_strength, average_earth_mag_gate_size)) {
				_control_status.flags.mag_field_disturbed = true;
				is_check_failing = true;
			}
		}
	}

	const Vector3f mag_earth = _R_to_earth * mag_sample;
	_mag_inclination = asinf(mag_earth(2) / fmaxf(mag_earth.norm(), 1e-4f));

	if (_params.ekf2_mag_check & static_cast<int32_t>(MagCheckMask::INCLINATION)) {
		if (PX4_ISFINITE(_wmm_inclination_rad)) {
			const float inc_tol_rad = radians(_params.ekf2_mag_chk_inc);
			const float inc_error_rad = wrap_pi(_mag_inclination - _wmm_inclination_rad);

			if (fabsf(inc_error_rad) > inc_tol_rad) {
				_control_status.flags.mag_field_disturbed = true;
				is_check_failing = true;
			}

		} else if (_params.ekf2_mag_check & static_cast<int32_t>(MagCheckMask::FORCE_WMM)) {
			is_check_failing = true;

		} else {
			// No check possible when the global position is unknown
			// TODO: add parameter to remember the inclination between boots
		}
	}

	if (is_check_failing || (_time_last_mag_check_failing == 0)) {
		_time_last_mag_check_failing = _time_delayed_us;
	}

	return (_time_delayed_us > _time_last_mag_check_failing + (uint64_t)_min_mag_health_time_us);
}

bool Ekf::isMeasuredMatchingExpected(const float measured, const float expected, const float gate)
{
	return (measured >= expected - gate)
	       && (measured <= expected + gate);
}

void Ekf::resetMagHeading(const Vector3f &mag)
{
	// use mag bias if variance good (unless configured for HEADING only)
	Vector3f mag_bias{0.f, 0.f, 0.f};
	const Vector3f mag_bias_var = getMagBiasVariance();

	if ((mag_bias_var.min() > 0.f) && (mag_bias_var.max() <= sq(_params.ekf2_mag_noise))) {
		mag_bias = _state.mag_B;
	}

	// calculate mag heading
	// rotate the magnetometer measurements into earth frame using a zero yaw angle
	const Dcmf R_to_earth = updateYawInRotMat(0.f, _R_to_earth);

	// the angle of the projection onto the horizontal gives the yaw angle
	const Vector3f mag_earth_pred = R_to_earth * (mag - mag_bias);

	// calculate the observed yaw angle and yaw variance
	const float declination = getMagDeclination();
	float yaw_new = -atan2f(mag_earth_pred(1), mag_earth_pred(0)) + declination;
	float yaw_new_variance = math::max(sq(_params.ekf2_head_noise), sq(0.01f));

	ECL_INFO("reset mag heading %.3f -> %.3f rad (bias:[%.3f, %.3f, %.3f], declination:%.1f)",
		 (double)getEulerYaw(_R_to_earth), (double)yaw_new,
		 (double)mag_bias(0), (double)mag_bias(1), (double)mag_bias(2),
		 (double)declination);

	// update quaternion states and corresponding covarainces
	resetQuatStateYaw(yaw_new, yaw_new_variance);

	_mag_heading_innov_lpf.reset(0.f);
	_control_status.flags.mag_heading_consistent = true;
}

/**
 * @brief 获取磁偏角
 */
float Ekf::getMagDeclination()
{
	// set source of magnetic declination for internal use
	if (_control_status.flags.mag_aligned_in_flight) {
		// Use value consistent with earth field state
		return atan2f(_state.mag_I(1), _state.mag_I(0));

	} else if ((_params.ekf2_decl_type & GeoDeclinationMask::USE_GEO_DECL)
		   && PX4_ISFINITE(_wmm_declination_rad)
		  ) {
		// if available use value returned by geo library
		return _wmm_declination_rad;

	} else if ((_params.ekf2_decl_type & GeoDeclinationMask::SAVE_GEO_DECL)
		   && PX4_ISFINITE(_params.ekf2_mag_decl) && (fabsf(_params.ekf2_mag_decl) > 0.f)
		  ) {
		// using saved mag declination
		return math::radians(_params.ekf2_mag_decl);
	}

	// otherwise unavailable
	return 0.f;
}

/**
 * @brief 更新世界磁力模型
 * @param latitude_deg 纬度（度）
 * @param longitude_deg 经度（度）
 * @return 是否成功更新磁力模型
 */
bool Ekf::updateWorldMagneticModel(const double latitude_deg, const double longitude_deg)
{
	// set the magnetic field data returned by the geo library using the current GPS position
	// 翻译：使用当前 GPS 位置设置 geo 库返回的磁场数据
	const float declination_rad = math::radians(get_mag_declination_degrees(latitude_deg, longitude_deg));
	const float inclination_rad = math::radians(get_mag_inclination_degrees(latitude_deg, longitude_deg));
	const float strength_gauss = get_mag_strength_gauss(latitude_deg, longitude_deg);

	if (PX4_ISFINITE(declination_rad) && PX4_ISFINITE(inclination_rad) && PX4_ISFINITE(strength_gauss)) {

		const bool declination_changed = (fabsf(declination_rad - _wmm_declination_rad) > math::radians(1.f));
		const bool inclination_changed = (fabsf(inclination_rad - _wmm_inclination_rad) > math::radians(1.f));
		const bool strength_changed = (fabsf(strength_gauss - _wmm_field_strength_gauss) > 0.01f);

		if (!PX4_ISFINITE(_wmm_declination_rad)
		    || !PX4_ISFINITE(_wmm_inclination_rad)
		    || !PX4_ISFINITE(_wmm_field_strength_gauss)
		    || !_wmm_earth_field_gauss.longerThan(0.f)
		    || !_wmm_earth_field_gauss.isAllFinite()
		    || declination_changed
		    || inclination_changed
		    || strength_changed
		   ) {

			ECL_DEBUG("WMM declination updated %.3f -> %.3f deg (lat=%.6f, lon=%.6f)",
				  (double)math::degrees(_wmm_declination_rad), (double)math::degrees(declination_rad),
				  (double)latitude_deg, (double)longitude_deg
				 );

			_wmm_declination_rad = declination_rad;
			_wmm_inclination_rad = inclination_rad;
			_wmm_field_strength_gauss = strength_gauss;

			_wmm_earth_field_gauss = Dcmf(Eulerf(0, -inclination_rad, declination_rad)) * Vector3f(strength_gauss, 0, 0);

			return true;
		}
	}

	return false;
}
