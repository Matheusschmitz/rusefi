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
 */

#pragma once

#include "drag_sequencer_state_generated.h"
#include <rusefi/timer.h>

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

	void onFastCallback() override;
	void onEngineStop() override;

	void update(efitick_t nowNt);

	// Lua: request a launch now (launch detect source Lua)
	void requestLuaLaunch();

	drag_state_e getState() const {
		return static_cast<drag_state_e>(dragState);
	}

	float getTimeSinceLaunch() const {
		return timeSinceLaunch;
	}

private:
	void enterNormal();
	void startRun(efitick_t nowNt, efitick_t launchNt, launch_detect_source_e source);
	void updateStaged(efitick_t nowNt, bool stagedNow);
	void updateRun(efitick_t nowNt);
	bool speedLaunchDetected() const;

	bool m_releasePending = false;
	efitick_t m_releaseStartNt = 0;
	efitick_t m_launchNt = 0;
	// end of STAGED, for sources detected just after the launch input was released
	Timer m_sinceStaged;
	bool m_wasStaged = false;
	Timer m_belowEndTps;
	bool m_belowEndTpsActive = false;
	bool m_prevSpeedBelowDetect = true;
};
