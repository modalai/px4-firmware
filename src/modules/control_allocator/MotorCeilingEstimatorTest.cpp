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


#include <gtest/gtest.h>
#include <utility>

#include "MotorCeilingEstimator.hpp"

static constexpr float RPM_MAX = 12000.f;
static constexpr float DT = 0.006f;

// Duty cycle of a motor that would reach rpm_limit at full duty cycle
static float dutyFor(float rpm, float rpm_limit)
{
	const float r = rpm / rpm_limit;
	return (1.f - MotorCeilingEstimator::LOAD_SHARE) * r + MotorCeilingEstimator::LOAD_SHARE * r * r;
}

static void run(MotorCeilingEstimator &estimator, float rpm, float duty, float seconds)
{
	for (float t = 0.f; t < seconds; t += DT) {
		estimator.update(rpm, duty, RPM_MAX, DT);
	}
}

class MotorCeilingEstimatorTest : public ::testing::Test
{
public:
	void SetUp() override { _estimator.setParameters(1.f, 0.2f); }

	MotorCeilingEstimator _estimator;
};

TEST_F(MotorCeilingEstimatorTest, StartsWithoutLimit)
{
	EXPECT_GT(_estimator.ratio(), 1.f);
}

TEST_F(MotorCeilingEstimatorTest, FindsTheLimitFromAnyOperatingPoint)
{
	for (float rpm : {6000.f, 8000.f, 10000.f, 11000.f}) {
		_estimator.reset();
		run(_estimator, rpm, dutyFor(rpm, 11000.f), 3.f);
		EXPECT_NEAR(_estimator.ratio() * RPM_MAX, 11000.f, 20.f) << rpm;
	}
}

TEST_F(MotorCeilingEstimatorTest, FreshBatteryIsNotLimited)
{
	run(_estimator, 11900.f, dutyFor(11900.f, 14500.f), 3.f);
	EXPECT_GT(_estimator.ratio(), 1.f);
}

TEST_F(MotorCeilingEstimatorTest, DutyMaxLeavesAMargin)
{
	_estimator.setParameters(0.97f, 0.2f);
	run(_estimator, 10000.f, dutyFor(10000.f, 11000.f), 3.f);
	const float ceiling = _estimator.ratio() * RPM_MAX;
	EXPECT_LT(ceiling, 11000.f);
	EXPECT_NEAR(dutyFor(ceiling, 11000.f), 0.97f, 0.002f);
}

TEST_F(MotorCeilingEstimatorTest, ShortAccelerationIsIgnored)
{
	// hover with a good battery, then 60 ms at full duty cycle while the RPM has not come up yet
	run(_estimator, 5400.f, dutyFor(5400.f, 14500.f), 3.f);
	run(_estimator, 7500.f, 1.f, 0.06f);
	EXPECT_GT(_estimator.ratio(), 1.f);
}

TEST_F(MotorCeilingEstimatorTest, ComesDownSlowlyAndGoesUpQuickly)
{
	auto time_to = [this](float rpm, float duty, auto done) {
		float t = 0.f;

		while (!done() && t < 5.f) {
			_estimator.update(rpm, duty, RPM_MAX, DT);
			t += DT;
		}

		return t;
	};

	const float down = time_to(10800.f, 1.f, [this]() { return _estimator.ratio() < 0.95f; });
	EXPECT_GT(down, 0.2f);
	EXPECT_LT(down, 0.6f);

	const float up = time_to(6000.f, dutyFor(6000.f, 14500.f), [this]() { return _estimator.ratio() > 1.f; });
	EXPECT_LT(up, 0.05f);
}

TEST_F(MotorCeilingEstimatorTest, BadDataIsNoLimit)
{
	run(_estimator, 10000.f, 1.f, 3.f);
	EXPECT_LT(_estimator.ratio(), 0.9f);

	// stopped, no duty cycle reported, reserved negative values, NaN
	for (auto sample : {std::pair<float, float> {0.f, 1.f}, {10000.f, 0.f}, {10000.f, -1.f}, {10000.f, NAN}, {NAN, 0.9f}}) {
		run(_estimator, 10000.f, 1.f, 3.f);
		run(_estimator, sample.first, sample.second, 1.f);
		EXPECT_GT(_estimator.ratio(), 1.f) << sample.first << " " << sample.second;
	}

	run(_estimator, 10000.f, 1.f, 3.f);

	for (int i = 0; i < 100; ++i) { _estimator.release(0.01f); }

	EXPECT_GT(_estimator.ratio(), 1.f);
}

TEST_F(MotorCeilingEstimatorTest, StaysWithinBounds)
{
	run(_estimator, 1500.f, 1.f, 5.f);
	EXPECT_NEAR(_estimator.ratio(), MotorCeilingEstimator::RATIO_MIN, 1e-3f);

	// no filter, no time
	_estimator.setParameters(1.f, 0.f);
	_estimator.update(12000.f, 1.f, RPM_MAX, 0.f);
	EXPECT_TRUE(PX4_ISFINITE(_estimator.ratio()));
	_estimator.update(12000.f, 1.f, RPM_MAX, DT);
	EXPECT_NEAR(_estimator.ratio(), 1.f, 1e-3f);
}

TEST_F(MotorCeilingEstimatorTest, CommandInvertsTheOutputDriver)
{
	const float a = 0.778f;

	for (float command : {0.f, 0.1f, 0.4f, 0.93f, 1.f}) {
		// see FunctionMotors::updateValues()
		const float b = 1.f - a;
		const float x = -b / (2.f * a) + sqrtf(b * b / (4.f * a * a) + command / a);
		const float rpm = 1500.f + x * (RPM_MAX - 1500.f);
		EXPECT_NEAR(MotorCeilingEstimator::commandFromRpm(rpm, 1500.f, RPM_MAX, a), command, 1e-4f);
	}

	EXPECT_FLOAT_EQ(MotorCeilingEstimator::commandFromRpm(18000.f, 1500.f, RPM_MAX, a), 1.f);
	EXPECT_FLOAT_EQ(MotorCeilingEstimator::commandFromRpm(6750.f, 1500.f, RPM_MAX, 0.f), 0.5f);
}

TEST_F(MotorCeilingEstimatorTest, RawRatioIsTheLatestMeasurementWithoutFilter)
{
	EXPECT_FALSE(PX4_ISFINITE(_estimator.ratioRaw())); // nothing measured yet

	run(_estimator, 10000.f, dutyFor(10000.f, 14000.f), 1.f);
	_estimator.update(10000.f, dutyFor(10000.f, 11000.f), RPM_MAX, DT);
	EXPECT_NEAR(_estimator.ratioRaw() * RPM_MAX, 11000.f, 20.f);
	EXPECT_GT(_estimator.ratio() * RPM_MAX, 13500.f);

	// not usable: duty cycle too low, bad data, no data
	_estimator.update(10000.f, 0.1f, RPM_MAX, DT);
	EXPECT_FALSE(PX4_ISFINITE(_estimator.ratioRaw()));
	_estimator.update(10000.f, 0.9f, RPM_MAX, DT);
	EXPECT_TRUE(PX4_ISFINITE(_estimator.ratioRaw()));
	_estimator.release(DT);
	EXPECT_FALSE(PX4_ISFINITE(_estimator.ratioRaw()));
	EXPECT_TRUE(PX4_ISFINITE(_estimator.ratio()));
}
