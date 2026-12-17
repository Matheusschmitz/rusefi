/*
 * @file engine_accel_tc.cpp
 *
 * See engine_accel_tc.h for the overview.
 */

#include "pch.h"
#include "engine_accel_tc.h"

#if EFI_LAUNCH_CONTROL

static constexpr uint8_t NOISE_FAULT_SAMPLES = 10;
static constexpr float MAX_REDUCTION = 200;

void EngineAccelTractionControl::setDefaultConfiguration() {
	engineConfiguration->engineAccelTcEnabled = false;
	engineConfiguration->engineAccelFilterHz = 10;
	engineConfiguration->engineAccelTcP = 20;
	engineConfiguration->engineAccelTcI = 0;
	engineConfiguration->engineAccelTcMaxRetard = 10;
	engineConfiguration->engineAccelTcMaxCut = 50;
	engineConfiguration->engineAccelShiftBlanking = 300;
	engineConfiguration->engineAccelMaxPhysical = 30000;
	for (int i = 0; i < ENGINE_ACCEL_GEAR_SIZE; i++) {
		engineConfiguration->engineAccelGearBins[i] = i + 1;
	}
	static const float timeBins[ENGINE_ACCEL_TIME_SIZE] = { 0, 0.25, 0.5, 1, 1.5, 2, 3, 5 };
	copyArray(engineConfiguration->engineAccelTimeBins, timeBins);
	for (int gear = 0; gear < ENGINE_ACCEL_GEAR_SIZE; gear++) {
		for (int t = 0; t < ENGINE_ACCEL_TIME_SIZE; t++) {
			// a placeholder: fill from logs of good runs
			engineConfiguration->engineAccelLimitTable[gear][t] = 8000 / (gear + 1);
		}
	}
}

void EngineAccelTractionControl::onFastCallback() {
	update(getTimeNowNt());
}

void EngineAccelTractionControl::onEngineStop() {
	resetDerivative();
	resetReduction();
	engineAccelNoiseFault = false;
	engineAccelDiscardCount = 0;
}

void EngineAccelTractionControl::resetDerivative() {
	m_hasPrevious = false;
	m_filterPrimed = false;
	engineAccel = 0;
}

void EngineAccelTractionControl::resetReduction() {
	m_integral = 0;
	engineAccelTcActive = false;
	engineAccelTcReduction = 0;
	engineAccelTcRetard = 0;
	engineAccelTcCut = 0;
}

// returns true when engineAccel holds a fresh value
bool EngineAccelTractionControl::updateDerivative(efitick_t nowNt, float rpm) {
	if (!m_hasPrevious) {
		m_hasPrevious = true;
		m_prevRpm = rpm;
		m_prevNt = nowNt;
		return false;
	}
	const float dt = NT2US(nowNt - m_prevNt) / 1e6f;
	if (dt <= 0) {
		return false;
	}
	const float raw = (rpm - m_prevRpm) / dt;
	m_prevRpm = rpm;
	m_prevNt = nowNt;

	const uint16_t maxPhysical = engineConfiguration->engineAccelMaxPhysical;
	if (maxPhysical > 0 && std::abs(raw) > maxPhysical) {
		if (engineAccelDiscardCount < 255) {
			engineAccelDiscardCount++;
		}
		if (engineAccelDiscardCount >= NOISE_FAULT_SAMPLES) {
			engineAccelNoiseFault = true;
		}
		return false;
	}
	engineAccelDiscardCount = 0;

	const uint8_t filterHz = engineConfiguration->engineAccelFilterHz;
	if (filterHz == 0 || !m_filterPrimed) {
		engineAccel = raw;
		m_filterPrimed = true;
	} else {
		const float rc = 1 / (2 * CONST_PI * filterHz);
		const float alpha = dt / (dt + rc);
		engineAccel += alpha * (raw - engineAccel);
	}
	return true;
}

void EngineAccelTractionControl::update(efitick_t nowNt) {
	const auto cfg = engineConfiguration;
	engineAccelTcArmed = false;
	engineAccelTcBlanking = false;

	const auto rpm = Sensor::get(SensorType::Rpm);
	engineAccelRpmInvalid = !rpm.Valid || rpm.Value <= 0;
	if (!cfg->engineAccelTcEnabled || engineAccelRpmInvalid) {
		resetDerivative();
		resetReduction();
		engineAccelDiscardCount = 0;
		return;
	}

	const bool fresh = updateDerivative(nowNt, rpm.Value);

	const auto& drag = engine->module<DragSequencer>().unmock();
	const bool inRun = drag.getState() == drag_state_e::Run;
	const bool burnout = engine->module<BurnoutController>().unmock().isActive();
	if (engineAccelNoiseFault || burnout || !(inRun || cfg->engineAccelTcOutsideRun)) {
		resetReduction();
		m_prevGear = drag.getDragGear();
		return;
	}
	engineAccelTcArmed = true;

	// shift blanking: a gear change or a flat shift
	const uint8_t dragGear = drag.getDragGear();
	const bool flatShift = engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied;
	if (flatShift || dragGear != m_prevGear) {
		m_blankingTimerStarted = true;
		m_blankingStartNt = nowNt;
	}
	m_prevGear = dragGear;
	if (m_blankingTimerStarted) {
		const float elapsedMs = NT2US(nowNt - m_blankingStartNt) / 1000.0f;
		if (elapsedMs < cfg->engineAccelShiftBlanking) {
			engineAccelTcBlanking = true;
			resetReduction();
			return;
		}
		m_blankingTimerStarted = false;
	}

	const float gear = dragGear >= 1 ? dragGear : clampF(1, cfg->dragGearFallback, 6);
	engineAccelLimit = interpolate3d(cfg->engineAccelLimitTable,
		cfg->engineAccelGearBins, gear,
		cfg->engineAccelTimeBins, drag.getTimeSinceLaunch());

	if (fresh) {
		const float dt = FAST_CALLBACK_PERIOD_MS / 1000.0f;
		const float error = (engineAccel - engineAccelLimit) / 1000.0f;
		const float proportional = std::max(0.0f, cfg->engineAccelTcP * error);
		const float candidate = clampF(0, m_integral + cfg->engineAccelTcI * error * dt, MAX_REDUCTION);
		// anti-windup: the integral does not grow while the output is saturated
		if (proportional + m_integral < MAX_REDUCTION || candidate < m_integral) {
			m_integral = candidate;
		}
		engineAccelTcReduction = clampF(0, proportional + m_integral, MAX_REDUCTION);
	}

	const float reduction = engineAccelTcReduction;
	engineAccelTcRetard = std::min(reduction, 100.0f) / 100.0f * cfg->engineAccelTcMaxRetard;
	engineAccelTcCut = clampF(0, reduction - 100, 100) / 100.0f * cfg->engineAccelTcMaxCut;
	engineAccelTcActive = reduction > 0;
}

float EngineAccelTractionControl::getSparkSkipRatio() const {
	return engineAccelTcCut / 100.0f;
}

float EngineAccelTractionControl::getTimingRetard() const {
	return engineAccelTcRetard;
}

#endif // EFI_LAUNCH_CONTROL
