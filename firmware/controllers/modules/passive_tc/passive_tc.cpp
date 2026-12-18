/*
 * @file passive_tc.cpp
 *
 * See passive_tc.h for the overview.
 */

#include "pch.h"
#include "passive_tc.h"

#if EFI_LAUNCH_CONTROL && EFI_DRAG_RACE

static constexpr float MAX_REDUCTION = 200;

void PassiveTractionControl::setDefaultConfiguration() {
	engineConfiguration->passiveTcEnabled = false;
	engineConfiguration->passiveTcSource = passive_tc_source_e::TablesOnly;
	engineConfiguration->passiveTcBand = 300;
	engineConfiguration->passiveTcP = 20;
	engineConfiguration->passiveTcMaxRetard = 10;
	engineConfiguration->passiveTcMaxCut = 50;
	engineConfiguration->passiveTcRecoveryRate = 200;
	for (int i = 0; i < PASSIVE_TC_GEAR_SIZE; i++) {
		config->passiveTcGearBins[i] = i + 1;
	}
	static const float timeBins[PASSIVE_TC_TIME_SIZE] = { 0, 0.25, 0.5, 1, 1.5, 2, 3, 5 };
	copyArray(config->passiveTcTimeBins, timeBins);
	static const float curveTime[PASSIVE_TC_CURVE_SIZE] = { 0, 0.25, 0.5, 0.75, 1, 1.5, 2, 3 };
	copyArray(config->passiveTcCurveTime, curveTime);
	// placeholders above any engine: no reduction until filled from a good run
	setArrayValues(config->passiveTcCurveRpm, 25000);
	setArrayValues(config->passiveTcCurveShaft, 25000);
}

void PassiveTractionControl::onEngineStop() {
	reset();
}

void PassiveTractionControl::reset() {
	passiveTcArmed = false;
	passiveTcActive = false;
	passiveTcTableTiming = 0;
	passiveTcTableCut = 0;
	passiveTcRpmTarget = 0;
	passiveTcShaftTarget = 0;
	passiveTcExcess = 0;
	passiveTcReduction = 0;
	passiveTcTiming = 0;
	passiveTcCut = 0;
	m_hasPrevious = false;
}

float PassiveTractionControl::curveExcess(float t) {
	const auto cfg = engineConfiguration;
	const auto source = cfg->passiveTcSource;
	const bool useRpm = source == passive_tc_source_e::EngineRpm || source == passive_tc_source_e::Both;
	const bool useShaft = source == passive_tc_source_e::OutputShaft || source == passive_tc_source_e::Both;

	float excess = 0;
	if (useRpm) {
		passiveTcRpmTarget = interpolate2d(t, config->passiveTcCurveTime, config->passiveTcCurveRpm);
		excess = std::max(excess, Sensor::getOrZero(SensorType::Rpm) - passiveTcRpmTarget - cfg->passiveTcBand);
	}
	if (useShaft) {
		passiveTcShaftTarget = interpolate2d(t, config->passiveTcCurveTime, config->passiveTcCurveShaft);
		const auto shaft = Sensor::get(SensorType::OutputShaftSpeed);
		passiveTcShaftInvalid = !shaft.Valid;
		if (shaft.Valid) {
			excess = std::max(excess, shaft.Value - passiveTcShaftTarget - cfg->passiveTcBand);
		}
	}
	return excess;
}

void PassiveTractionControl::update(efitick_t nowNt) {
	const auto cfg = engineConfiguration;
	passiveTcShaftInvalid = false;

	const auto& drag = engine->module<DragSequencer>().unmock();
	if (!cfg->passiveTcEnabled || drag.getState() != drag_state_e::Run) {
		reset();
		return;
	}
	passiveTcArmed = true;

	const float t = drag.getTimeSinceLaunch();
	const uint8_t dragGear = drag.getDragGear();
	const float gear = dragGear >= 1 ? dragGear : clampF(1, cfg->dragGearFallback, 6);

	passiveTcTableTiming = interpolate3d(config->passiveTcTimingTable,
		config->passiveTcGearBins, gear, config->passiveTcTimeBins, t);
	passiveTcTableCut = clampF(0, interpolate3d(config->passiveTcCutTable,
		config->passiveTcGearBins, gear, config->passiveTcTimeBins, t), 100);

	passiveTcExcess = curveExcess(t);
	const float target = clampF(0, cfg->passiveTcP * passiveTcExcess / 100, MAX_REDUCTION);

	const float dt = m_hasPrevious ? NT2US(static_cast<int32_t>(static_cast<uint32_t>(nowNt) - m_prevNt)) / 1e6f : 0;
	m_hasPrevious = true;
	m_prevNt = static_cast<uint32_t>(nowNt);
	if (target >= passiveTcReduction || cfg->passiveTcRecoveryRate == 0) {
		passiveTcReduction = target;
	} else {
		passiveTcReduction = std::max(target, passiveTcReduction - cfg->passiveTcRecoveryRate * dt);
	}

	const float reduction = passiveTcReduction;
	const float curveRetard = std::min(reduction, 100.0f) / 100.0f * cfg->passiveTcMaxRetard;
	const float curveCut = clampF(0, reduction - 100, 100) / 100.0f * cfg->passiveTcMaxCut;
	passiveTcTiming = passiveTcTableTiming - curveRetard;
	passiveTcCut = std::min(100.0f, passiveTcTableCut + curveCut);
	passiveTcActive = passiveTcTiming != 0 || passiveTcCut > 0;
}

float PassiveTractionControl::getSparkSkipRatio() const {
	return passiveTcCut / 100.0f;
}

float PassiveTractionControl::getTimingAdder() const {
	return passiveTcTiming;
}

#endif // EFI_LAUNCH_CONTROL && EFI_DRAG_RACE
