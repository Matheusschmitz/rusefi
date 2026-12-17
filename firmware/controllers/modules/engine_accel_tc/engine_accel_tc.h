/*
 * @file engine_accel_tc.h
 *
 * [tag:engine_accel_tc] Traction control by engine acceleration.
 *
 * When the tyre spins, the engine accelerates faster than the car can. This limits the rise of
 * RPM (rpm/s) without wheel speed sensors, so it also works with the front wheels in the air.
 *
 *  - engineAccel: derivative of RPM at the fast callback rate, low pass filtered
 *    (engineAccelFilterHz). A sample above engineAccelMaxPhysical is discarded; ten in a row
 *    latch engineAccelNoiseFault until the engine stops.
 *  - limit: engineAccelLimitTable by drag gear (the fallback gear when unknown) and time since
 *    launch.
 *  - reduction (0..200 %) = P x error + integral, error in 1000 rpm/s above the limit. The
 *    integral grows above the limit and decays below it. 0..100 % retards timing up to
 *    engineAccelTcMaxRetard, 100..200 % cuts sparks up to engineAccelTcMaxCut through the
 *    torque reduction arbiter (owner EngineAccel, the traction limiter selection).
 *  - armed only during the drag RUN unless engineAccelTcOutsideRun; never during burnout or
 *    with invalid RPM; engineAccelShiftBlanking after a drag gear change and while a flat shift
 *    is active resets the reduction.
 * Tests: test_engine_accel_tc.cpp.
 */

#pragma once

#include "engine_accel_tc_state_generated.h"

class EngineAccelTractionControl : public engine_accel_tc_state_s, public EngineModule {
public:
	using interface_t = EngineAccelTractionControl;

	void setDefaultConfiguration() override;
	void onFastCallback() override;
	void onEngineStop() override;

	void update(efitick_t nowNt);

	// spark limiter request, 0..1
	float getSparkSkipRatio() const;
	// degrees of timing removed, >= 0
	float getTimingRetard() const;

private:
	void resetDerivative();
	void resetReduction();
	bool updateDerivative(efitick_t nowNt, float rpm);

	bool m_hasPrevious = false;
	float m_prevRpm = 0;
	efitick_t m_prevNt = 0;
	bool m_filterPrimed = false;
	float m_integral = 0;
	uint8_t m_prevGear = 0;
	bool m_blankingTimerStarted = false;
	efitick_t m_blankingStartNt = 0;
};
