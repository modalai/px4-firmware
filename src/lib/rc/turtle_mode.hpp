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
 * @file turtle_mode.hpp
 *
 * Turtle (crash flip) mode request from the manual control setpoint. Header only, shared by
 * the voxl_esc driver and the SIH simulator so that both ask the same question of the same
 * switch.
 */

#pragma once

#include <stdint.h>

#include <uORB/topics/manual_control_setpoint.h>

namespace turtle_mode
{

/** Turtle mode selector: which auxiliary channel requests turtle mode (RC source). */
static constexpr int32_t MODE_DISABLED = 0;
static constexpr int32_t MODE_AUX1 = 1;
static constexpr int32_t MODE_AUX2 = 2;

/** An auxiliary channel above this value requests turtle mode. */
static constexpr float AUX_THRESHOLD = 0.0f;
/** Setpoint used when no auxiliary channel is selected. */
static constexpr float AUX_DISABLED_SETPOINT = -0.1f;

/**
 * Does the manual control setpoint request turtle mode?
 *
 * @param manual_control_setpoint  latest manual control setpoint
 * @param mode                     MODE_DISABLED, MODE_AUX1 or MODE_AUX2 (RC source)
 * @param button                   MAVLink MANUAL_CONTROL button index (0..15), -1 = none (MAVLink source)
 * @return true if turtle mode is requested
 */
inline bool requested(const manual_control_setpoint_s &manual_control_setpoint, int32_t mode, int32_t button)
{
	bool activate = false;

	if (manual_control_setpoint.data_source >= manual_control_setpoint_s::SOURCE_MAVLINK_0
	    && button >= 0) {
		// MAVLink source: use buttons field directly
		activate = (manual_control_setpoint.buttons & (1 << button)) != 0;

	} else if (manual_control_setpoint.data_source == manual_control_setpoint_s::SOURCE_RC) {
		// RC source: use the selected aux channel
		float setpoint = AUX_DISABLED_SETPOINT;

		if (mode == MODE_AUX1) {
			setpoint = manual_control_setpoint.aux1;

		} else if (mode == MODE_AUX2) {
			setpoint = manual_control_setpoint.aux2;
		}

		activate = (setpoint > AUX_THRESHOLD);
	}

	return activate;
}

} // namespace turtle_mode
