/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * @file MotorCeilingEstimator.hpp
 *
 * Estimates the highest RPM that a motor behind an RPM controlled ESC can reach right now, from the
 * RPM and the duty cycle that the ESC reports.
 *
 * An RPM controlled ESC cannot tell the mixer that it ran out of voltage: the motor just stays
 * below its setpoint. The duty cycle shows how much is left. At steady state it splits into a part
 * that is proportional to the RPM (back-EMF) and a part that grows with the RPM squared (propeller
 * load times winding resistance). With r = rpm / highest rpm:
 *
 *     duty = (1 - LOAD_SHARE) * r + LOAD_SHARE * r^2
 *
 * Solving for r gives the highest RPM = rpm / r. Battery voltage, airflow through the propeller,
 * temperature and damage all show up in the measured duty cycle, so none of them has to be known.
 *
 * A motor that is accelerating needs extra duty cycle, which looks like a low ceiling. The estimate
 * is therefore filtered: slow to come down, quick to go back up.
 */

#pragma once

#include <math.h>

#include <mathlib/mathlib.h>

class MotorCeilingEstimator
{
public:
	/** Share of the duty cycle that overcomes the winding resistance at full duty cycle. An error here
	 *  shrinks to nothing as the motor gets close to its limit, which is where the ceiling matters. */
	static constexpr float LOAD_SHARE = 0.25f;

	/** The ceiling goes back up this much faster than it comes down */
	static constexpr float RELEASE_SPEEDUP = 4.f;

	/** Below these the motor is far from its limit and the ratio is too coarse to use */
	static constexpr float MIN_DUTY = 0.3f;
	static constexpr float MIN_RPM = 1000.f;

	/** Bounds of the ceiling relative to the configured maximum RPM. The upper one is above 1 so that
	 *  short dips during acceleration are averaged out before they can reduce anything. */
	static constexpr float RATIO_MIN = 0.5f;
	static constexpr float RATIO_MAX = 1.5f;

	/**
	 * @param duty_max duty cycle at which a motor counts as saturated (0..1]
	 * @param time_constant filter time constant for a falling ceiling [s]
	 */
	void setParameters(float duty_max, float time_constant)
	{
		_ratio_at_duty_max = rpmRatio(math::constrain(duty_max, MIN_DUTY, 1.f));
		_time_constant = math::max(time_constant, 0.f);
	}

	/** Forget the past: no limit */
	void reset()
	{
		_ratio = RATIO_MAX;
		_ratio_raw = NAN;
	}

	/**
	 * Add a measurement
	 * @param rpm measured RPM (sign is ignored)
	 * @param duty measured duty cycle [0..1]
	 * @param rpm_max configured maximum RPM
	 * @param dt time since the last call [s]
	 */
	void update(float rpm, float duty, float rpm_max, float dt)
	{
		float ratio = RATIO_MAX;
		_ratio_raw = NAN;
		rpm = fabsf(rpm);

		// written so that NaN ends up as "no limit"
		if ((duty >= MIN_DUTY) && (rpm >= MIN_RPM) && (rpm_max >= MIN_RPM)) {
			_ratio_raw = rpm / rpm_max * _ratio_at_duty_max / rpmRatio(math::min(duty, 1.f));
			ratio = math::constrain(_ratio_raw, RATIO_MIN, RATIO_MAX);
		}

		filter(ratio, dt);
	}

	/** No measurement available: let go of the limit */
	void release(float dt)
	{
		_ratio_raw = NAN;
		filter(RATIO_MAX, dt);
	}

	/** Ceiling relative to the configured maximum RPM, more than 1 means there is spare RPM */
	float ratio() const { return _ratio; }

	/** Same from the last measurement alone, without filter and bounds. NAN if it was not usable. For logging. */
	float ratioRaw() const { return _ratio_raw; }

	/**
	 * Motor command [0..1] that results in the given RPM. This is what the output driver does with a
	 * motor command, backwards: linearization with THR_MDL_FAC, then scaling to the RPM range.
	 */
	static float commandFromRpm(float rpm, float rpm_min, float rpm_max, float thrust_factor)
	{
		const float x = math::constrain((rpm - rpm_min) / (rpm_max - rpm_min), 0.f, 1.f);

		if (thrust_factor > FLT_EPSILON && thrust_factor <= 1.f) {
			return thrust_factor * x * x + (1.f - thrust_factor) * x;
		}

		return x;
	}

private:
	/** @return rpm / highest rpm for a duty cycle, see the equation at the top */
	static float rpmRatio(float duty)
	{
		constexpr float b = 1.f - LOAD_SHARE;
		return (-b + sqrtf(b * b + 4.f * LOAD_SHARE * duty)) / (2.f * LOAD_SHARE);
	}

	void filter(float ratio, float dt)
	{
		const float time_constant = (ratio < _ratio) ? _time_constant : _time_constant / RELEASE_SPEEDUP;
		_ratio += (ratio - _ratio) * math::constrain(dt / (time_constant + dt + FLT_EPSILON), 0.f, 1.f);
	}

	float _ratio{RATIO_MAX};
	float _ratio_raw{NAN};
	float _ratio_at_duty_max{1.f};
	float _time_constant{0.2f};
};
