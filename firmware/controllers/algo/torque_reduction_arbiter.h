/**
 * @file torque_reduction_arbiter.h
 *
 * Single combination point for torque reduction requests.
 *
 * Launch, rolling launch, shift torque reduction (flat shift), traction control and Lua each
 * hand their spark cut request to the arbiter instead of feeding the spark limiters directly.
 * The arbiter combines them, applies the result to the soft and hard spark limiters and reports
 * which function contributed the most, so a log can answer "who cut here?".
 *
 * Combination rule: the legacy one, kept identical so existing tunes behave the same
 * (see TorqueReductionArbiter.legacyEquivalence):
 *  - soft limiter: Lua soft request, plus traction, engine acceleration, passive and active
 *    traction control unless useHardSkipInTraction
 *  - hard limiter: Lua hard request, plus the four traction requests if useHardSkipInTraction, plus launch,
 *    shift torque reduction, rolling launch, burnout and the per-gear RPM limit
 * Requests are 0..1 ratios and are summed without clamping; a target of 1 or more cuts every
 * spark the limiter is allowed to cut.
 *
 * [tag:drag_traction_max] Exception: engine acceleration, passive and active traction control
 * all react to the same tyre spin, so only the largest of the three counts (it is then added to
 * the legacy traction request). Summing would cut twice for one spin: a passive table that
 * already removes torque plus the closed loop correcting the remaining slip. The same rule
 * applies to their timing retard in getRunningAdvance(); a positive passive timing value is an
 * advance from the table and is still added. A launch simulation with passive plus active
 * control gave a 60 ft about 10 ms quicker with the largest request than with the sum, on
 * tracks with 15 % less to 10 % more grip than the passive calibration.
 *
 * Timing: see TorqueReductionArbiter::startTimingUpdate().
 *
 * LimpManager protections (main rev limiter, launch full cut, ...) are applied on top of this.
 */

#pragma once

#include <cstdint>

// Values are logged as torqueReductionSparkCutOwner: append only, never renumber.
// [tag:drag_menu] torqueOwnerList in tunerstudio.template.ini names these values - keep the order
enum class TorqueReductionOwner : uint8_t {
	None = 0,
	Lua = 1,
	Traction = 2,
	Launch = 3,
	ShiftTorqueReduction = 4,
	RollingLaunch = 5,
	Burnout = 6,
	Gear = 7,
	EngineAccel = 8,
	PassiveTraction = 9,
	ActiveTraction = 10,
};

struct SparkCutRequests {
	float luaSoft = 0;
	float luaHard = 0;
	float traction = 0;
	float launch = 0;
	float shiftTorqueReduction = 0;
	float rollingLaunch = 0;
	float burnout = 0;
	float gearLimit = 0;
	// [tag:engine_accel_tc] uses the traction limiter selection
	float engineAccel = 0;
	// [tag:passive_tc] uses the traction limiter selection
	float passiveTraction = 0;
	// [tag:active_tc] uses the traction limiter selection
	float activeTraction = 0;
};

struct SparkCutDecision {
	float softRatio = 0;
	float hardRatio = 0;
	// the request with the largest contribution, None when nothing is cut
	TorqueReductionOwner owner = TorqueReductionOwner::None;
};

SparkCutDecision arbitrateSparkCut(const SparkCutRequests& requests, bool tractionUsesHardLimiter);

class TorqueReductionArbiter {
public:
	/*
	 * Timing channel: reporting only. The ignition advance calculation still applies the
	 * timing changes itself; the arbiter records which function determined the result.
	 * An absolute timing override (launch, shift torque reduction) wins over retards; among
	 * retards the largest one wins.
	 */
	void startTimingUpdate();
	void reportTimingOverride(TorqueReductionOwner owner);
	// retardDegrees > 0 means less advance
	void reportTimingRetard(TorqueReductionOwner owner, float retardDegrees);

	TorqueReductionOwner getTimingOwner() const;

	// Combines the requests, applies them to the engine's spark limiters and publishes log channels.
	void updateSparkCut(const SparkCutRequests& requests);

	const SparkCutDecision& getSparkCut() const {
		return m_sparkCut;
	}

private:
	void publishTimingOwner();

	SparkCutDecision m_sparkCut;

	TorqueReductionOwner m_timingOverride = TorqueReductionOwner::None;
	TorqueReductionOwner m_timingRetardOwner = TorqueReductionOwner::None;
	float m_largestTimingRetard = 0;
};
