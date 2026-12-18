/*
 * @file engine_accel_tc.h
 *
 * [tag:engine_accel_tc] Traction control by engine acceleration.
 *
 * When the tyre spins, the engine accelerates faster than the car can. This limits the rise of
 * RPM (rpm/s) without wheel speed sensors, so it also works with the front wheels in the air.
 *
 *  - engineAccel: measured from the crank teeth, not from the RPM sensor. The cycle RPM sensor
 *    changes once per 720 degrees, so its 5 ms derivative is a staircase of zeros and steps that
 *    hides a tyre spin. onEnginePhase records the time of the first tooth at or after every
 *    firing boundary (720 / cylindersCount degrees). At each boundary the speed over the last
 *    window is compared with the speed over the window before it:
 *      accel = (rpm(window i) - rpm(window i-1)) / (time between the window centres)
 *    A window holds whole firings and starts on the same tooth, so firing ripple and tooth
 *    geometry cancel. Even fire engines with an even cylinder count repeat every 360 degrees and
 *    use a 360 degree window; odd fire engines (any timing_offset_cylinder) and odd cylinder
 *    counts repeat only every 720 degrees, a 360 degree window would compare different halves
 *    of the cycle, so they use 720 degrees. A window shorter than engineAccelMinWindowMs also
 *    switches to 720 degrees to keep the noise down at high RPM.
 *    The fast callback low pass filters the latest sample (engineAccelFilterHz). A sample above
 *    engineAccelMaxPhysical is discarded; ten in a row latch engineAccelNoiseFault until the
 *    engine stops. No sample for ENGINE_ACCEL_STALE_MS resets the measurement.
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
	void onEngineStop() override;
	// trigger context: records the firing boundary samples and computes the acceleration
	void onEnginePhase(float rpm, efitick_t edgeTimestamp, angle_t currentPhase, angle_t nextPhase) override;

	// called by EngineState::periodicFastCallback before the ignition calculation, see [tag:drag_tc_order]
	void update(efitick_t nowNt);

	// spark limiter request, 0..1
	float getSparkSkipRatio() const;
	// degrees of timing removed, >= 0
	float getTimingRetard() const;

private:
	void resetDerivative();
	void resetReduction();
	bool updateDerivative(efitick_t nowNt);
	bool isEvenFire() const;

	// trigger context state
	static constexpr int SAMPLE_COUNT = 2 * MAX_CYLINDER_COUNT + 1;
	// 8 bytes: the low 32 bits of the tick are enough for the differences, a window is far
	// shorter than the 32 bit wrap. This buffer is the largest part of the module state, and
	// on F4 the module lives in CCM, see [tag:drag_ccm_budget].
	struct BoundarySample {
		uint32_t nt;
		float angle;
	};
	// Members are grouped by size so the class has no alignment padding.
	BoundarySample m_samples[SAMPLE_COUNT];
	efitick_t m_lastToothNt = 0;
	// published by the trigger context under a sequence lock (odd while writing)
	volatile efitick_t m_isrSampleNt = 0;
	volatile float m_isrAccel = 0;
	volatile uint32_t m_isrSeq = 0;
	volatile uint16_t m_isrWindow = 0;
	volatile bool m_resetSamples = false;
	uint8_t m_sampleHead = 0;
	uint8_t m_sampleCount = 0;
	bool m_haveTooth = false;
	float m_lastPhase = 0;
	float m_angle = 0;
	int32_t m_lastBoundary = 0;

	// fast callback state
	efitick_t m_prevNt = 0;
	efitick_t m_reductionNt = 0;
	efitick_t m_blankingStartNt = 0;
	uint32_t m_lastSeq = 0;
	float m_integral = 0;
	bool m_hasPrevious = false;
	bool m_filterPrimed = false;
	bool m_hasReductionNt = false;
	bool m_blankingTimerStarted = false;
	uint8_t m_prevGear = 0;
};
