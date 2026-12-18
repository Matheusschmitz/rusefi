/*
 * @file passive_tc.h
 *
 * [tag:passive_tc] Passive traction control: a pre-calibrated profile by time since launch,
 * without comparing wheels. Acts only during the drag RUN (it needs t = 0); an unconfirmed launch
 * still acts (launchUnconfirmed marks it).
 *
 *  A. tables by drag gear (the fallback gear when unknown) and time since launch:
 *     passiveTcTimingTable (timing added, negative removes) and passiveTcCutTable (spark cut %).
 *  B. target curve (passiveTcSource): engine RPM and/or output shaft speed against a curve by time
 *     since launch. Above curve + passiveTcBand the reduction is passiveTcP per 100 rpm of excess
 *     (Both: the larger excess). It rises at once and returns at passiveTcRecoveryRate.
 *     0..100 % removes timing up to passiveTcMaxRetard, 100..200 % cuts sparks up to passiveTcMaxCut.
 *     An invalid output shaft speed disables the shaft curve (Both continues with engine RPM)
 *     and sets passiveTcShaftInvalid.
 *  The table cut and the curve cut are summed (up to 100 %) and go through the torque reduction
 *  arbiter (owner PassiveTraction, the traction limiter selection); the timing changes are added
 *  to the running advance.
 *
 * Boost and throttle by time since launch use the existing blends with the "Time since launch"
 * axis. Tests: test_passive_tc.cpp.
 */

#pragma once

#include "passive_tc_state_generated.h"

class PassiveTractionControl : public passive_tc_state_s, public EngineModule {
public:
	using interface_t = PassiveTractionControl;

	void setDefaultConfiguration() override;
	void onEngineStop() override;

	// called by EngineState::periodicFastCallback before the ignition calculation, see [tag:drag_tc_order]
	void update(efitick_t nowNt);

	// spark limiter request, 0..1
	float getSparkSkipRatio() const;
	// timing added to the running advance, negative removes timing
	float getTimingAdder() const;

private:
	void reset();
	float curveExcess(float timeSinceLaunch);

	// low 32 bits of the tick: refreshed on every update or cleared by reset(), so the interval
	// stays far below the wrap. Saves CCM on F4, see [tag:drag_ccm_budget].
	uint32_t m_prevNt = 0;
	bool m_hasPrevious = false;
};
