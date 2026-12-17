/*
 * @file active_tc.cpp
 *
 * See active_tc.h for the overview.
 */

#include "pch.h"
#include "active_tc.h"

#if EFI_LAUNCH_CONTROL

static constexpr float MAX_REDUCTION = 200;

void ActiveTractionControl::setDefaultConfiguration() {
	engineConfiguration->activeTcEnabled = false;
	engineConfiguration->activeTcMinSpeed = 10;
	engineConfiguration->activeTcP = 5;
	engineConfiguration->activeTcI = 0;
	engineConfiguration->activeTcD = 0;
	engineConfiguration->activeTcMaxRetard = 10;
	engineConfiguration->activeTcMaxCut = 50;
	engineConfiguration->activeTcRecoveryRate = 200;
	static const uint8_t speedBins[ACTIVE_TC_SPEED_SIZE] = { 10, 30, 60, 100, 150, 200 };
	for (int i = 0; i < ACTIVE_TC_SPEED_SIZE; i++) {
		engineConfiguration->activeTcSpeedBins[i] = speedBins[i];
	}
	for (int gear = 0; gear < ACTIVE_TC_GEAR_SIZE; gear++) {
		engineConfiguration->activeTcGearBins[gear] = gear + 1;
		for (int s = 0; s < ACTIVE_TC_SPEED_SIZE; s++) {
			// a starting point: less slip in higher gears
			engineConfiguration->activeTcTargetTable[gear][s] = std::max(6, 20 - 3 * gear);
		}
	}
}

void ActiveTractionControl::onFastCallback() {
	update(getTimeNowNt());
}

void ActiveTractionControl::onEngineStop() {
	reset();
}

void ActiveTractionControl::setKnob(float percent) {
	m_knob = clampF(0, percent, 100);
}

void ActiveTractionControl::resetLua() {
	m_knob = 100;
}

void ActiveTractionControl::reset() {
	m_integral = 0;
	m_hasPrevious = false;
	activeTcArmed = false;
	activeTcActive = false;
	activeTcReduction = 0;
	activeTcRetard = 0;
	activeTcCut = 0;
}

void ActiveTractionControl::update(efitick_t nowNt) {
	const auto cfg = engineConfiguration;
	activeTcKnob = m_knob;
	activeTcSlipInvalid = false;
	activeTcBelowMinSpeed = false;
	if (!cfg->activeTcEnabled) {
		reset();
		return;
	}

	const auto ratio = Sensor::get(SensorType::WheelSlipRatio);
	if (!ratio.Valid || !std::isfinite(ratio.Value) || (cfg->activeTcSlipInverted && ratio.Value <= 0)) {
		activeTcSlipInvalid = true;
		activeTcSlip = 0;
		reset();
		return;
	}
	activeTcSlip = 100 * ((cfg->activeTcSlipInverted ? 1 / ratio.Value : ratio.Value) - 1);

	const auto speed = Sensor::get(SensorType::VehicleSpeed);
	if (!speed.Valid || speed.Value < cfg->activeTcMinSpeed) {
		activeTcBelowMinSpeed = true;
		reset();
		return;
	}

	const auto& drag = engine->module<DragSequencer>().unmock();
	const bool inRun = drag.getState() == drag_state_e::Run;
	const bool burnout = engine->module<BurnoutController>().unmock().isActive();
	if (burnout || !(inRun || cfg->activeTcOutsideRun)) {
		reset();
		return;
	}
	activeTcArmed = true;

	const uint8_t dragGear = drag.getDragGear();
	const float gear = dragGear >= 1 ? dragGear : clampF(1, cfg->dragGearFallback, 6);
	activeTcTarget = interpolate3d(cfg->activeTcTargetTable,
		cfg->activeTcGearBins, gear, cfg->activeTcSpeedBins, speed.Value) * m_knob / 100;

	const float dt = m_hasPrevious ? NT2US(nowNt - m_prevNt) / 1e6f : 0;
	const float slipRate = m_hasPrevious && dt > 0 ? (activeTcSlip - m_prevSlip) / dt : 0;
	m_hasPrevious = true;
	m_prevNt = nowNt;
	m_prevSlip = activeTcSlip;

	const float error = activeTcSlip - activeTcTarget;
	const float proportional = cfg->activeTcP * error;
	const float derivative = cfg->activeTcD * slipRate / 100;
	const float candidate = clampF(0, m_integral + cfg->activeTcI * error * dt, MAX_REDUCTION);
	// anti-windup: the integral does not grow while the output is saturated
	if (proportional + derivative + m_integral < MAX_REDUCTION || candidate < m_integral) {
		m_integral = candidate;
	}
	const float target = clampF(0, proportional + m_integral + derivative, MAX_REDUCTION);

	if (target >= activeTcReduction || cfg->activeTcRecoveryRate == 0) {
		activeTcReduction = target;
	} else {
		activeTcReduction = std::max(target, activeTcReduction - cfg->activeTcRecoveryRate * dt);
	}

	const float reduction = activeTcReduction;
	activeTcRetard = std::min(reduction, 100.0f) / 100.0f * cfg->activeTcMaxRetard;
	activeTcCut = clampF(0, reduction - 100, 100) / 100.0f * cfg->activeTcMaxCut;
	activeTcActive = reduction > 0;
}

float ActiveTractionControl::getSparkSkipRatio() const {
	return activeTcCut / 100.0f;
}

float ActiveTractionControl::getTimingRetard() const {
	return activeTcRetard;
}

#endif // EFI_LAUNCH_CONTROL
