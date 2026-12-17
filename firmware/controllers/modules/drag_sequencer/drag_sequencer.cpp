/*
 * @file drag_sequencer.cpp
 *
 * See drag_sequencer.h for the overview.
 */

#include "pch.h"
#include "drag_sequencer.h"

#if EFI_LAUNCH_CONTROL

// Vehicle speed and Lua launches are still attributed to STAGED this long after the launch input
// was released: the driver releases the input first and the car moves a moment later.
static constexpr float STAGED_HOLDOFF_S = 1.0f;

void DragSequencer::requestLuaLaunch() {
	luaLaunchRequest = true;
}

void DragSequencer::onFastCallback() {
	update(getTimeNowNt());
}

void DragSequencer::onEngineStop() {
	// a stall ends the run and the staging; the run counter is kept
	enterNormal();
	m_wasStaged = false;
	m_prevSpeedBelowDetect = true;
	luaLaunchRequest = false;
	stagedInputStuck = false;
	m_candidatePending = false;
	m_confirmedDetectedGear = 0;
}

void DragSequencer::enterNormal() {
	dragState = static_cast<uint8_t>(drag_state_e::Normal);
	timeSinceLaunch = 0;
	m_releasePending = false;
	m_belowEndTpsActive = false;
}

bool DragSequencer::speedLaunchDetected() const {
	if (engineConfiguration->launchDetectSpeed == 0) {
		return false;
	}
	auto speed = Sensor::get(SensorType::VehicleSpeed);
	return speed.Valid && m_prevSpeedBelowDetect && speed.Value >= engineConfiguration->launchDetectSpeed;
}

void DragSequencer::startRun(efitick_t nowNt, efitick_t launchNt, launch_detect_source_e source) {
	dragState = static_cast<uint8_t>(drag_state_e::Run);
	launchDetectSourceUsed = static_cast<uint8_t>(source);
	m_launchNt = launchNt;
	m_releasePending = false;
	m_belowEndTpsActive = false;
	launchConfirmed = false;
	launchUnconfirmed = false;
	falseStart = false;
	shiftCount = 0;
	m_peakRpm = Sensor::getOrZero(SensorType::Rpm);
	m_lastShiftNt = launchNt;
	// a flat shift already in progress at launch is not a shift
	m_prevFlatShift = engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied;
	updateRun(nowNt);
}

void DragSequencer::update(efitick_t nowNt) {
	updateState(nowNt);
	updateGear(nowNt);
}

void DragSequencer::updateState(efitick_t nowNt) {
	const bool luaRequest = luaLaunchRequest;
	luaLaunchRequest = false;

	if (!engineConfiguration->dragSequencerEnabled) {
		enterNormal();
		m_wasStaged = false;
		return;
	}

	// [tag:burnout_mode] BURNOUT while burnout mode is active, outside a run; NORMAL afterwards,
	// from where the launch input stages as usual
	if (getState() != drag_state_e::Run) {
		if (engine->module<BurnoutController>().unmock().isActive()) {
			enterNormal();
			dragState = static_cast<uint8_t>(drag_state_e::Burnout);
			m_wasStaged = false;
			auto speed = Sensor::get(SensorType::VehicleSpeed);
			m_prevSpeedBelowDetect = !speed.Valid || speed.Value < engineConfiguration->launchDetectSpeed;
			return;
		}
		if (getState() == drag_state_e::Burnout) {
			enterNormal();
		}
	}

	const auto& launch = engine->launchController;
	const bool stagedNow = engineConfiguration->launchControlEnabled
		&& launch.isLaunchLatched && launch.speedCondition;
	if (stagedNow) {
		m_wasStaged = true;
		m_sinceStaged.reset(nowNt);
		stagedInputStuck = false;
	}
	const bool recentlyStaged = m_wasStaged && m_sinceStaged.getElapsedSeconds(nowNt) < STAGED_HOLDOFF_S;
	const bool stagedAllowed = recentlyStaged || engineConfiguration->launchDetectAllowUnstaged;
	const bool speedDetected = speedLaunchDetected();

	switch (getState()) {
	case drag_state_e::Run:
		updateRun(nowNt);
		break;
	case drag_state_e::Staged:
		updateStaged(nowNt, stagedNow);
		break;
	default:
		if (stagedNow) {
			dragState = static_cast<uint8_t>(drag_state_e::Staged);
			falseStart = false;
		} else if (stagedAllowed) {
			const auto source = engineConfiguration->launchDetectSource;
			if (source == launch_detect_source_e::Lua && luaRequest) {
				startRun(nowNt, nowNt, launch_detect_source_e::Lua);
			} else if (source != launch_detect_source_e::Lua && speedDetected) {
				// vehicle speed source, or the speed fallback of the launch input release source
				startRun(nowNt, nowNt, launch_detect_source_e::VehicleSpeed);
			}
		}
		break;
	}

	if (getState() == drag_state_e::Staged) {
		// The Lua source may also launch directly from STAGED
		if (engineConfiguration->launchDetectSource == launch_detect_source_e::Lua && luaRequest) {
			startRun(nowNt, nowNt, launch_detect_source_e::Lua);
		} else if (speedDetected) {
			// launch input still held while the car moves: vehicle speed source, or stuck input fallback
			startRun(nowNt, nowNt, launch_detect_source_e::VehicleSpeed);
		}
	}

	auto speed = Sensor::get(SensorType::VehicleSpeed);
	m_prevSpeedBelowDetect = !speed.Valid || speed.Value < engineConfiguration->launchDetectSpeed;
}

void DragSequencer::updateStaged(efitick_t nowNt, bool stagedNow) {
	const auto& launch = engine->launchController;
	const bool inputHeld = launch.activateSwitchCondition;

	if (engineConfiguration->launchDetectSource == launch_detect_source_e::SwitchRelease) {
		if (!inputHeld) {
			if (!m_releasePending) {
				// t = 0 is the first released sample; the debounce only validates it
				m_releasePending = true;
				m_releaseStartNt = nowNt;
			}
			const float releasedMs = NT2US(nowNt - m_releaseStartNt) / 1000.0f;
			if (releasedMs >= engineConfiguration->launchDetectDebounceMs) {
				startRun(nowNt, m_releaseStartNt, launch_detect_source_e::SwitchRelease);
			}
			return;
		}
		// input back before the debounce elapsed: a blip, keep STAGED
		m_releasePending = false;
	}

	if (!stagedNow) {
		// input held while the car is above the launch speed threshold: stuck input
		stagedInputStuck = inputHeld && !launch.speedCondition;
		enterNormal();
	}
}

void DragSequencer::updateRun(efitick_t nowNt) {
	timeSinceLaunch = NT2US(nowNt - m_launchNt) / 1e6f;

	if (!launchConfirmed && !launchUnconfirmed) {
		if (engineConfiguration->launchConfirmSpeed == 0) {
			launchConfirmed = true;
			runCounter++;
		} else {
			auto speed = Sensor::get(SensorType::VehicleSpeed);
			if (!speed.Valid) {
				if (engineConfiguration->launchRejectUnconfirmed) {
					falseStart = true;
					enterNormal();
					return;
				}
				launchUnconfirmed = true;
				runCounter++;
			} else if (speed.Value >= engineConfiguration->launchConfirmSpeed) {
				launchConfirmed = true;
				runCounter++;
			} else if (1000 * timeSinceLaunch > engineConfiguration->launchConfirmWindowMs) {
				falseStart = true;
				enterNormal();
				return;
			}
		}
	}

	if (engineConfiguration->runMaxTime > 0 && timeSinceLaunch >= engineConfiguration->runMaxTime) {
		enterNormal();
		return;
	}

	if (engineConfiguration->runEndOnBrake && engine->engineState.brakePedalState) {
		enterNormal();
		return;
	}

	if (engineConfiguration->runEndTps > 0) {
		auto tps = Sensor::get(SensorType::DriverThrottleIntent);
		if (tps.Valid && tps.Value < engineConfiguration->runEndTps) {
			if (!m_belowEndTpsActive) {
				m_belowEndTpsActive = true;
				m_belowEndTps.reset(nowNt);
			}
			if (1000 * m_belowEndTps.getElapsedSeconds(nowNt) >= engineConfiguration->runEndTpsTimeMs) {
				enterNormal();
				return;
			}
		} else {
			m_belowEndTpsActive = false;
		}
	}
}

void DragSequencer::countShifts(efitick_t nowNt, float rpm) {
	const bool flatShift = engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied;
	const bool intervalOk = 1000 * (NT2US(nowNt - m_lastShiftNt) / 1e6f) >= engineConfiguration->shiftMinIntervalMs;
	bool shift = engineConfiguration->shiftCountFlatShift && flatShift && !m_prevFlatShift && intervalOk;
	m_prevFlatShift = flatShift;

	m_peakRpm = std::max(m_peakRpm, rpm);
	const uint8_t dropPercent = engineConfiguration->shiftRpmDropPercent;
	if (!shift && dropPercent > 0 && intervalOk && rpm < m_peakRpm * (1 - dropPercent / 100.0f)) {
		shift = true;
	}
	if (!shift) {
		return;
	}

	const uint8_t gears = engineConfiguration->totalGearsCount > 0 ? engineConfiguration->totalGearsCount : 6;
	if (1 + shiftCount < gears) {
		shiftCount++;
	}
	m_lastShiftNt = nowNt;
	m_peakRpm = rpm;
}

void DragSequencer::updateGear(efitick_t nowNt) {
	if (!engineConfiguration->dragSequencerEnabled) {
		dragGear = 0;
		gearFallbackActive = false;
		gearRpmLimitActive = false;
		return;
	}

	const bool inRun = getState() == drag_state_e::Run;
	const float rpm = Sensor::getOrZero(SensorType::Rpm);
	uint8_t gear = 0;

	switch (engineConfiguration->dragGearSource) {
	case drag_gear_source_e::ShiftCounter:
		if (inRun) {
			countShifts(nowNt, rpm);
			gear = 1 + shiftCount;
		}
		break;
	case drag_gear_source_e::Lua:
		gear = luaDragGear;
		break;
	default: {
		const auto detected = Sensor::get(SensorType::DetectedGear);
		const uint8_t raw = detected.Valid && detected.Value >= 1 ? static_cast<uint8_t>(detected.Value) : 0;
		if (raw == m_confirmedDetectedGear) {
			m_candidatePending = false;
		} else {
			if (!m_candidatePending || m_candidateGear != raw) {
				m_candidatePending = true;
				m_candidateGear = raw;
				m_candidateSinceNt = nowNt;
			}
			if (1000 * (NT2US(nowNt - m_candidateSinceNt) / 1e6f) >= engineConfiguration->gearChangeConfirmTime) {
				m_confirmedDetectedGear = raw;
				m_candidatePending = false;
			}
		}
		gear = m_confirmedDetectedGear;
		break;
	}
	}

	if (gear > 6) {
		gear = 0;
	}
	gearFallbackActive = inRun && gear == 0;
	if (gearFallbackActive) {
		gear = clampF(1, engineConfiguration->dragGearFallback, 6);
	}
	dragGear = gear;

	const int index = gearIndex();
	const uint16_t limit = index >= 0 ? engineConfiguration->dragGearRpmLimit[index] : 0;
	if (limit == 0) {
		gearRpmLimitActive = false;
	} else if (rpm >= limit) {
		gearRpmLimitActive = true;
	} else if (rpm < limit - engineConfiguration->dragGearRpmLimitHyst) {
		gearRpmLimitActive = false;
	}
}

int DragSequencer::gearIndex() const {
	return dragGear >= 1 && dragGear <= 6 ? dragGear - 1 : -1;
}

float DragSequencer::getGearSparkSkipRatio() const {
	return gearRpmLimitActive ? 1.0f : 0.0f;
}

float DragSequencer::getGearTimingAdder() const {
	const int index = gearIndex();
	return index >= 0 ? engineConfiguration->dragGearTimingAdder[index] : 0;
}

float DragSequencer::getGearBoostTargetAdder() const {
	const int index = gearIndex();
	return index >= 0 ? engineConfiguration->dragGearBoostTargetAdder[index] : 0;
}

#endif // EFI_LAUNCH_CONTROL
