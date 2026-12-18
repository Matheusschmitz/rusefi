/*
 * @file drag_sequencer.h
 *
 * Drag run state machine: NORMAL -> STAGED -> RUN -> NORMAL.
 *
 * STAGED: launch control armed (activation input held, latch armed) and below the launch speed
 * threshold. RUN starts at the detected launch (t = 0) and ends at the configured end of run.
 * timeSinceLaunch (0 outside RUN) is published as a log channel and as the "Time since launch"
 * GPPWM channel, so the existing blend tables can be scheduled by time since launch.
 *
 * Evaluated in the fast callback after launch control: t = 0 has the fast callback resolution
 * (about 5 ms), not an input interrupt timestamp.
 *
 * BURNOUT is shown while burnout mode is active (burnout.h). ROLLING is reserved for a later phase.
 *
 * [tag:drag_gear] Drag gear (dragGear, 0 = none) selects the per-gear controls:
 *  - Detected gear: the gear detector (DetectedGear), used once stable for gearChangeConfirmTime;
 *  - Shift counter: during a run only, 1 + shifts counted since launch. A shift is the start of a
 *    flat shift (shiftCountFlatShift) or RPM falling shiftRpmDropPercent below its peak since the
 *    last shift; shifts closer than shiftMinIntervalMs are ignored and the count stops at
 *    totalGearsCount (6 when unset);
 *  - Lua: setDragGear(n).
 * During a run, a source without a gear uses dragGearFallback (gearFallbackActive). Outside a run
 * an unknown gear stays 0 and the per-gear controls are neutral. Per gear: an RPM limit that cuts
 * every spark (hard limiter, TorqueReductionOwner::Gear) with dragGearRpmLimitHyst, a timing adder
 * and a closed loop boost target adder. dragGear is also the "Drag gear" GPPWM channel.
 * Tests: test_drag_gear.cpp.
 */

#pragma once

#include "drag_sequencer_state_generated.h"
#include <rusefi/timer.h>

// [tag:drag_menu] dragStateList in tunerstudio.template.ini names these values - keep the order
enum class drag_state_e : uint8_t {
	Normal = 0,
	Burnout = 1,
	Staged = 2,
	Rolling = 3,
	Run = 4,
};

class DragSequencer : public drag_sequencer_state_s, public EngineModule {
public:
	using interface_t = DragSequencer;

	void onEngineStop() override;

	// called by EngineState::periodicFastCallback before the ignition calculation, see [tag:drag_tc_order]
	void update(efitick_t nowNt);

	// Lua: request a launch now (launch detect source Lua)
	void requestLuaLaunch();

	drag_state_e getState() const {
		return static_cast<drag_state_e>(dragState);
	}

	float getTimeSinceLaunch() const {
		return timeSinceLaunch;
	}

	uint8_t getDragGear() const {
		return dragGear;
	}

	// per-gear controls, neutral without a gear
	float getGearSparkSkipRatio() const;
	float getGearTimingAdder() const;
	float getGearBoostTargetAdder() const;

private:
	void updateState(efitick_t nowNt);
	void updateGear(efitick_t nowNt);
	void countShifts(efitick_t nowNt, float rpm);
	int gearIndex() const;
	void enterNormal();
	void startRun(efitick_t nowNt, efitick_t launchNt, launch_detect_source_e source);
	void updateStaged(efitick_t nowNt, bool stagedNow);
	void updateRun(efitick_t nowNt);
	bool speedLaunchDetected() const;

	// grouped by size: Engine and its modules live in CCM on F4, see [tag:drag_ccm_budget]
	// shift counter
	float m_peakRpm = 0;
	bool m_prevFlatShift = false;
	bool m_releasePending = false;
	bool m_wasStaged = false;
	bool m_belowEndTpsActive = false;
	bool m_prevSpeedBelowDetect = true;
	// detected gear confirmation
	uint8_t m_confirmedDetectedGear = 0;
	uint8_t m_candidateGear = 0;
	bool m_candidatePending = false;

	efitick_t m_releaseStartNt = 0;
	efitick_t m_launchNt = 0;
	efitick_t m_candidateSinceNt = 0;
	efitick_t m_lastShiftNt = 0;
	// end of STAGED, for sources detected just after the launch input was released
	Timer m_sinceStaged;
	Timer m_belowEndTps;
};
