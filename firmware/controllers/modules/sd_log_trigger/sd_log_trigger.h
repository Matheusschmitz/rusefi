/*
 * @file sd_log_trigger.h
 *
 * Conditional SD logging (phase 1): start/stop SD card logging based on trigger
 * conditions (RPM with hysteresis + optional TPS/MAP/VSS, or a toggle button),
 * so we avoid huge idle/cruise logs and capture only the interesting events.
 *
 * [tag:sd_log_drag] With sdLogDuringDragRun the drag race sequencer holds the log from
 * BURNOUT, ROLLING or STAGED to the end of RUN, then for sdLogStopDelay. With conditional
 * logging it starts the log whatever the RPM, TPS, MAP and speed conditions or the toggle
 * button say. While it holds the log, also with unconditional logging, getLogFrequency()
 * returns sdCardDragLogFrequency (when non-zero) so the run is logged at a higher rate than
 * cruising; mlgLogger() in mmc_card.cpp paces the writes with it.
 *
 * See also test_sd_log_trigger.cpp
 */

#pragma once

#include "debounce.h"

class SdLogTrigger : public EngineModule {
public:
	void onSlowCallback() override;
	// registers the toggle button pin so it takes part in pin-conflict detection
	void onConfigurationChange(engine_configuration_s const* previousConfig) override;

	// Should the SD logger be writing right now?
	bool shouldLog() const {
		return m_state == SD_LOG_UNCONDITIONAL || m_state == SD_LOG_ACTIVE || m_state == SD_LOG_STOP_DELAY
			|| m_state == SD_LOG_DRAG;
	}

	// Why it is or is not logging - drives the "SD: Logging state" indicator
	sd_log_state_e getState() const {
		return m_state;
	}

	// true while the drag race sequencer holds the log (sdLogDuringDragRun)
	bool isDragLogging() const {
		return m_dragLogging;
	}

	// SD log rate in Hz, 1..250
	int getLogFrequency() const;

private:
	bool m_logging = false;
	sd_log_state_e m_state = SD_LOG_DISABLED;

	// counts time since RPM dropped below the stop threshold
	Timer m_stopTimer;

	// drag race: holds the log while the sequencer is outside NORMAL, then for the stop delay
	bool updateDragHold();
	bool m_dragLogging = false;
	bool m_dragSeen = false;
	Timer m_dragEndTimer;

	// toggle button (press to start, press again to stop)
	ButtonDebounce m_button{"sd_log"};
	bool m_buttonInited = false;
	bool m_lastButtonLevel = false;
};
