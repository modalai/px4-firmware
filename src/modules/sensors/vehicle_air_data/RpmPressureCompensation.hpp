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
#include <uORB/topics/esc_status.h>

namespace sensors
{

/**
 * Adds back the static-pressure depression the props induce at the baro.
 *
 * Correction = gain * (rpm_rms^2 - IDLE^2) / (REF^2 - IDLE^2), capped at MAX_CORRECTION_PA,
 * low-pass filtered with TAU_S. In-air raw pressure tracks RPM with ~0 lag, so no delay is used.
 *
 * Takeoff: the first armed rise through STARTUP_RPM (after idle) holds the correction at zero
 * for STARTUP_DELAY_S, then acquires it with STARTUP_TAU_S, blending back to the normal path
 * between 2 and 3 s after the crossing. Resets on disarm.
 *
 * Gain <= 0 disables the compensation.
 */
class RpmPressureCompensation
{
public:
	static constexpr float IDLE_RPM = 4000.f;
	static constexpr float REFERENCE_RPM = 13000.f;
	static constexpr float MAX_CORRECTION_PA = 80.f;
	static constexpr uint64_t TELEMETRY_TIMEOUT_US = 250000;
	static constexpr float TAU_S = 0.05f;
	static constexpr float STARTUP_RPM = 8000.f;
	static constexpr uint64_t STARTUP_DELAY_US = 400000;
	static constexpr float STARTUP_TAU_S = 0.15f;
	static constexpr uint64_t STARTUP_BLEND_START_US = 2000000;
	static constexpr uint64_t STARTUP_END_US = 3000000;

	void Update(uint64_t now, const esc_status_s &esc, float gain_pa, bool armed)
	{
		const bool enabled = std::isfinite(gain_pa) && gain_pa > 0.f;

		if (now < _last_update) {
			_last_update = 0;
			_filtered_pa = 0.f;
			ResetStartup();
		}

		const bool count_valid = esc.esc_count > 0 && esc.esc_count <= esc_status_s::CONNECTED_ESC_MAX;
		_rpm_valid = count_valid && esc.timestamp > 0 && esc.timestamp <= now
			     && now - esc.timestamp <= TELEMETRY_TIMEOUT_US;
		float squared_rpm_sum = 0.f;

		if (count_valid) {
			const uint16_t expected_online = (1u << esc.esc_count) - 1u;
			_rpm_valid = _rpm_valid && (esc.esc_online_flags & expected_online) == expected_online;

			for (unsigned i = 0; i < esc.esc_count; ++i) {
				const auto &motor = esc.esc[i];

				if (motor.timestamp == 0 || motor.timestamp > now || now - motor.timestamp > TELEMETRY_TIMEOUT_US
				    || motor.esc_rpm < 0 || motor.esc_rpm > 40000
				    || motor.esc_state == esc_report_s::ESC_STATE_TURTLE_MODE) {
					_rpm_valid = false;
				}

				const float rpm = static_cast<float>(motor.esc_rpm);
				squared_rpm_sum += rpm * rpm;
			}
		}

		_rpm_rms = _rpm_valid ? sqrtf(squared_rpm_sum / esc.esc_count) : NAN;
		_target_pa = 0.f;

		if (_rpm_valid && enabled) {
			const float normalized_load = (_rpm_rms * _rpm_rms - IDLE_RPM * IDLE_RPM)
						      / (REFERENCE_RPM * REFERENCE_RPM - IDLE_RPM * IDLE_RPM);
			const float requested_pa = gain_pa * normalized_load;
			_target_pa = requested_pa < 0.f ? 0.f : (requested_pa > MAX_CORRECTION_PA ? MAX_CORRECTION_PA : requested_pa);
		}

		if (!enabled) {
			_filtered_pa = 0.f;
			_applied_pa = 0.f;

		} else {
			if (_last_update > 0 && now > _last_update) {
				const float elapsed_s = (now - _last_update) * 1e-6f;
				const float dt = elapsed_s < 0.1f ? elapsed_s : 0.1f;
				// Smooth both motor-load changes and loss of RPM telemetry.
				_filtered_pa += dt / (TAU_S + dt) * (_target_pa - _filtered_pa);
			}

			_applied_pa = _filtered_pa;
		}

		UpdateStartup(now, esc.timestamp, armed, enabled);
		_last_update = now;
	}

	float applied_pa() const { return _applied_pa; }

private:
	void ResetStartup()
	{
		_startup_timestamp = 0;
		_previous_rpm_timestamp = 0;
		_previous_rpm = NAN;
		_startup_fast_pa = 0.f;
		_startup_weight = 0.f;
		_startup_ready = false;
		_startup_used = false;
		_startup_active = false;
	}

	void StopStartup()
	{
		_previous_rpm_timestamp = 0;
		_previous_rpm = NAN;
		_startup_fast_pa = 0.f;
		_startup_weight = 0.f;
		_startup_ready = false;
		_startup_active = false;
	}

	void UpdateStartup(uint64_t now, uint64_t rpm_timestamp, bool armed, bool enabled)
	{
		_startup_weight = 0.f;

		if (!armed) {
			ResetStartup();
			return;
		}

		if (!enabled || !_rpm_valid) {
			StopStartup();
			return;
		}

		if (_startup_used && !_startup_active) {
			return;
		}

		const bool new_rpm = rpm_timestamp != _previous_rpm_timestamp;

		if (new_rpm && _previous_rpm_timestamp > 0
		    && (rpm_timestamp < _previous_rpm_timestamp
			|| rpm_timestamp - _previous_rpm_timestamp > TELEMETRY_TIMEOUT_US)) {
			StopStartup();
			return;
		}

		if (!_startup_used && _rpm_rms <= IDLE_RPM) {
			_startup_ready = true;
		}

		if (new_rpm) {
			if (!_startup_used && _startup_ready && _previous_rpm_timestamp > 0
			    && _previous_rpm < STARTUP_RPM && _rpm_rms >= STARTUP_RPM) {
				const float fraction = (STARTUP_RPM - _previous_rpm) / (_rpm_rms - _previous_rpm);
				_startup_timestamp = _previous_rpm_timestamp
						     + static_cast<uint64_t>(fraction * (rpm_timestamp - _previous_rpm_timestamp));
				_startup_fast_pa = 0.f;
				_startup_used = true;
				_startup_active = true;
			}

			_previous_rpm_timestamp = rpm_timestamp;
			_previous_rpm = _rpm_rms;
		}

		if (!_startup_active) {
			return;
		}

		const uint64_t age_us = now - _startup_timestamp;

		if (age_us >= STARTUP_END_US) {
			StopStartup();
			return;
		}

		_startup_weight = 1.f;
		const uint64_t fast_start = _startup_timestamp + STARTUP_DELAY_US;

		if (now >= fast_start) {
			const uint64_t previous = _last_update > fast_start ? _last_update : fast_start;
			const float elapsed_s = (now - previous) * 1e-6f;
			const float dt = elapsed_s < 0.1f ? elapsed_s : 0.1f;

			if (dt > 0.f) {
				_startup_fast_pa += dt / (STARTUP_TAU_S + dt) * (_target_pa - _startup_fast_pa);
			}
		}

		if (age_us >= STARTUP_BLEND_START_US) {
			_startup_weight = static_cast<float>(STARTUP_END_US - age_us)
					  / static_cast<float>(STARTUP_END_US - STARTUP_BLEND_START_US);
		}

		// Only the startup response is temporary; the normal correction keeps running.
		_applied_pa = _startup_weight * _startup_fast_pa + (1.f - _startup_weight) * _filtered_pa;
	}

	uint64_t _last_update{0};
	float _filtered_pa{0.f};
	float _applied_pa{0.f};
	float _target_pa{0.f};
	float _rpm_rms{NAN};
	bool _rpm_valid{false};
	uint64_t _startup_timestamp{0};
	uint64_t _previous_rpm_timestamp{0};
	float _previous_rpm{NAN};
	float _startup_fast_pa{0.f};
	float _startup_weight{0.f};
	bool _startup_ready{false};
	bool _startup_used{false};
	bool _startup_active{false};
};

} // namespace sensors
