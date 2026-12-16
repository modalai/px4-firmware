/****************************************************************************
 *
 *   Copyright (c) 2026 ModalAI, Inc. All rights reserved.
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

#include <cmath>
#include <cstdint>
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/parameter_update.h>

using namespace time_literals;

/**
 * ICM42688P accelerometer Z corrections for IMU heating and prop airflow cooling.
 *
 * Temperature rate (ICM42688_DT_COMP): correction = -coefficient * dT/dt, using the IMU
 * temperature low-pass filtered with TEMP_TAU_S and differentiated every GRADIENT_INTERVAL_US.
 *
 * Takeoff gate: prop-wash cooling at spool-up first moves accel Z opposite to the bench
 * thermal-rate response, so the temperature-rate correction is held at zero while the motors
 * spin below ICM42688_TKO_RPM, and for DT_GATE_DELAY_S after RPM first crosses it, then ramps in
 * with DT_GATE_TAU_S. Restarts only after the motors stop. With the motors stopped, or without
 * RPM telemetry for longer than GATE_TIMEOUT_US, the full correction is used.
 *
 * Airflow offset (ICM42688_AIR_OFF): added while RPM is above ICM42688_TKO_RPM (released below
 * 75 % of it).
 *
 * ICM42688_TKO_RPM 0 disables the takeoff gate (full temperature-rate correction at all times)
 * and the airflow offset.
 *
 * Both act on the sensor Z axis before the driver rotation. ESC telemetry is only read while
 * one of the parameters is non-zero.
 */
class ICM42688PThermalCompensation : public ModuleParams
{
public:
	static constexpr float SPINNING_RPM = 1000.f;
	static constexpr float MAX_RPM = 40000.f;
	static constexpr uint64_t TELEMETRY_TIMEOUT_US = 250000;
	static constexpr uint64_t GATE_TIMEOUT_US = 1000000;
	static constexpr float DT_GATE_DELAY_S = 1.5f;
	static constexpr float DT_GATE_TAU_S = 1.f;
	static constexpr float TEMP_TAU_S = 0.5f;
	static constexpr uint64_t GRADIENT_INTERVAL_US = 100000;
	static constexpr float MAX_DT_CORRECTION = 0.5f;
	static constexpr float MAX_AIR_OFFSET = 0.1f;

	ICM42688PThermalCompensation() : ModuleParams(nullptr) {}

	/**
	 * Call once per FIFO read.
	 * @param now         current time (us)
	 * @param temperature IMU temperature (degC)
	 */
	void Update(uint64_t now, float temperature)
	{
		if (_parameter_update_sub.updated() || !_parameters_initialized) {
			parameter_update_s param_update;
			_parameter_update_sub.copy(&param_update);
			updateParams();
			_parameters_initialized = true;
		}

		const float dt_coefficient = _param_icm42688_dt_comp.get();
		const float air_offset = _param_icm42688_air_off.get();
		const float takeoff_rpm = static_cast<float>(_param_icm42688_tko_rpm.get());
		const bool dt_enabled = std::isfinite(dt_coefficient) && fabsf(dt_coefficient) > 0.f;
		const bool air_enabled = std::isfinite(air_offset) && fabsf(air_offset) > 0.f;

		if (!dt_enabled && !air_enabled) {
			Reset();
			return;
		}

		esc_status_s esc;

		if (_esc_status_sub.update(&esc)) {
			UpdateEsc(esc);
		}

		const bool rpm_valid = _esc_valid && _esc_timestamp > 0 && now >= _esc_timestamp
				       && now - _esc_timestamp <= TELEMETRY_TIMEOUT_US;

		UpdateAirOffset(rpm_valid, air_enabled, air_offset, takeoff_rpm);
		UpdateDtGate(now, rpm_valid, takeoff_rpm);
		UpdateTemperatureRate(now, temperature, dt_enabled, dt_coefficient);
	}

	/** accel Z correction (m/s^2) in the sensor frame, before the driver rotation */
	float z_correction() const { return _air_offset_applied - _dt_correction; }

private:
	void Reset()
	{
		_esc_valid = false;
		_air_offset_active = false;
		_air_offset_applied = 0.f;
		_gate_last_valid_rpm = 0;
		_motors_spinning = false;
		_spool_active = false;
		_dt_gate_weight = 1.f;
		_dt_correction = 0.f;
		_temperature_initialized = false;
	}

	void UpdateEsc(const esc_status_s &esc)
	{
		_esc_timestamp = esc.timestamp;
		_esc_valid = esc.esc_count > 0 && esc.esc_count <= esc_status_s::CONNECTED_ESC_MAX;
		float squared_rpm_sum = 0.f;

		for (unsigned i = 0; _esc_valid && i < esc.esc_count; ++i) {
			const float rpm = static_cast<float>(esc.esc[i].esc_rpm);
			_esc_valid = (esc.esc_online_flags & (1u << i)) && std::isfinite(rpm) && rpm >= 0.f && rpm <= MAX_RPM;
			squared_rpm_sum += rpm * rpm;
		}

		_esc_rpm_rms = _esc_valid ? sqrtf(squared_rpm_sum / esc.esc_count) : NAN;
	}

	void UpdateAirOffset(bool rpm_valid, bool enabled, float air_offset, float takeoff_rpm)
	{
		if (!enabled || !rpm_valid || takeoff_rpm <= 0.f) {
			_air_offset_active = false;

		} else if (_esc_rpm_rms >= takeoff_rpm) {
			_air_offset_active = true;

		} else if (_esc_rpm_rms < takeoff_rpm * 0.75f) {
			_air_offset_active = false;
		}

		if (_air_offset_active) {
			_air_offset_applied = air_offset < -MAX_AIR_OFFSET ? -MAX_AIR_OFFSET
					      : (air_offset > MAX_AIR_OFFSET ? MAX_AIR_OFFSET : air_offset);

		} else {
			_air_offset_applied = 0.f;
		}
	}

	void UpdateDtGate(uint64_t now, bool rpm_valid, float takeoff_rpm)
	{
		if (takeoff_rpm <= 0.f) {
			// gate disabled
			_motors_spinning = false;
			_spool_active = false;
			_dt_gate_weight = 1.f;
			return;
		}

		if (rpm_valid) {
			_gate_last_valid_rpm = now;

			if (_esc_rpm_rms < SPINNING_RPM) {
				_motors_spinning = false;
				_spool_active = false;

			} else {
				_motors_spinning = true;

				if (!_spool_active && _esc_rpm_rms >= takeoff_rpm) {
					_spool_active = true;
					_spool_start = now;
				}
			}

		} else if (_gate_last_valid_rpm == 0 || now < _gate_last_valid_rpm
			   || now - _gate_last_valid_rpm > GATE_TIMEOUT_US) {
			_motors_spinning = false;
			_spool_active = false;
		}

		if (!_motors_spinning) {
			_dt_gate_weight = 1.f;

		} else if (!_spool_active) {
			// spinning, not yet at takeoff RPM
			_dt_gate_weight = 0.f;

		} else {
			const float x = (now - _spool_start) * 1e-6f - DT_GATE_DELAY_S;
			_dt_gate_weight = (x <= 0.f) ? 0.f : 1.f - expf(-x / DT_GATE_TAU_S);
		}
	}

	void UpdateTemperatureRate(uint64_t now, float temperature, bool enabled, float coefficient)
	{
		if (!enabled) {
			_dt_correction = 0.f;
			_temperature_initialized = false;
			return;
		}

		if (!std::isfinite(temperature)) {
			return;
		}

		if (!_temperature_initialized || now < _temperature_timestamp) {
			_temperature_filtered = temperature;
			_temperature_gradient_reference = temperature;
			_temperature_timestamp = now;
			_gradient_timestamp = now;
			_temperature_initialized = true;
			return;
		}

		const float elapsed_s = (now - _temperature_timestamp) * 1e-6f;
		const float dt = elapsed_s < 0.1f ? elapsed_s : 0.1f;
		_temperature_filtered += dt / (TEMP_TAU_S + dt) * (temperature - _temperature_filtered);
		_temperature_timestamp = now;

		const uint64_t gradient_age_us = now - _gradient_timestamp;

		if (gradient_age_us >= GRADIENT_INTERVAL_US) {
			const float gradient = (_temperature_filtered - _temperature_gradient_reference) / (gradient_age_us * 1e-6f);
			_temperature_gradient_reference = _temperature_filtered;
			_gradient_timestamp = now;

			const float correction = _dt_gate_weight * coefficient * gradient;
			_dt_correction = correction < -MAX_DT_CORRECTION ? -MAX_DT_CORRECTION
					 : (correction > MAX_DT_CORRECTION ? MAX_DT_CORRECTION : correction);
		}
	}

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	bool _parameters_initialized{false};

	// ESC telemetry
	uint64_t _esc_timestamp{0};
	float _esc_rpm_rms{NAN};
	bool _esc_valid{false};

	// airflow offset
	float _air_offset_applied{0.f};
	bool _air_offset_active{false};

	// temperature-rate takeoff gate
	uint64_t _gate_last_valid_rpm{0};
	uint64_t _spool_start{0};
	float _dt_gate_weight{1.f};
	bool _motors_spinning{false};
	bool _spool_active{false};

	// temperature rate
	uint64_t _temperature_timestamp{0};
	uint64_t _gradient_timestamp{0};
	float _temperature_filtered{NAN};
	float _temperature_gradient_reference{NAN};
	float _dt_correction{0.f};
	bool _temperature_initialized{false};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::ICM42688_DT_COMP>) _param_icm42688_dt_comp,
		(ParamFloat<px4::params::ICM42688_AIR_OFF>) _param_icm42688_air_off,
		(ParamInt<px4::params::ICM42688_TKO_RPM>) _param_icm42688_tko_rpm
	)
};
