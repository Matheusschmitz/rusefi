/*
 * @file engine_accel_tc.cpp
 *
 * See engine_accel_tc.h for the overview.
 */

#include "pch.h"
#include "engine_accel_tc.h"

#if EFI_LAUNCH_CONTROL && EFI_DRAG_RACE

static constexpr uint8_t NOISE_FAULT_SAMPLES = 10;
static constexpr float MAX_REDUCTION = 200;
// no firing sample for this long: the measurement restarts
static constexpr float ENGINE_ACCEL_STALE_MS = 100;
// a tooth gap above this, in time or angle, is a discontinuity (stall, resync)
static constexpr float TOOTH_GAP_MS = 200;
static constexpr float TOOTH_GAP_DEG = 360;

void EngineAccelTractionControl::setDefaultConfiguration() {
	engineConfiguration->engineAccelTcEnabled = false;
	engineConfiguration->engineAccelFilterHz = 25;
	engineConfiguration->engineAccelMinWindowMs = 10;
	engineConfiguration->engineAccelTcP = 20;
	engineConfiguration->engineAccelTcI = 0;
	engineConfiguration->engineAccelTcMaxRetard = 10;
	engineConfiguration->engineAccelTcMaxCut = 50;
	engineConfiguration->engineAccelShiftBlanking = 300;
	engineConfiguration->engineAccelMaxPhysical = 60000;
	for (int i = 0; i < ENGINE_ACCEL_GEAR_SIZE; i++) {
		config->engineAccelGearBins[i] = i + 1;
	}
	static const float timeBins[ENGINE_ACCEL_TIME_SIZE] = { 0, 0.25, 0.5, 1, 1.5, 2, 3, 5 };
	copyArray(config->engineAccelTimeBins, timeBins);
	for (int gear = 0; gear < ENGINE_ACCEL_GEAR_SIZE; gear++) {
		for (int t = 0; t < ENGINE_ACCEL_TIME_SIZE; t++) {
			// a placeholder: fill from logs of good runs
			config->engineAccelLimitTable[gear][t] = 8000 / (gear + 1);
		}
	}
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
	m_resetSamples = true;
	// a write in progress (odd sequence) belongs to the old measurement
	m_lastSeq = (m_isrSeq + 1) & ~1u;
	engineAccel = 0;
	engineAccelWindow = 0;
}

bool EngineAccelTractionControl::isEvenFire() const {
	const size_t cylinders = engineConfiguration->cylindersCount;
	if (cylinders % 2 != 0) {
		return false;
	}
	for (size_t i = 0; i < cylinders && i < MAX_CYLINDER_COUNT; i++) {
		if (engineConfiguration->timing_offset_cylinder[i] != 0) {
			return false;
		}
	}
	return true;
}

void EngineAccelTractionControl::onEnginePhase(float /*rpm*/, efitick_t edgeTimestamp,
		angle_t currentPhase, angle_t /*nextPhase*/) {
	const auto cfg = engineConfiguration;
	const size_t cylinders = cfg->cylindersCount;
	if (!cfg->engineAccelTcEnabled || cylinders < 1 || cylinders > MAX_CYLINDER_COUNT) {
		return;
	}
	if (m_resetSamples) {
		m_resetSamples = false;
		m_haveTooth = false;
	}

	// continuous crank angle
	float delta = currentPhase - m_lastPhase;
	if (delta <= 0) {
		delta += 720;
	}
	const float gapMs = NT2USF(edgeTimestamp - m_lastToothNt) / 1000.0f;
	if (!m_haveTooth || delta > TOOTH_GAP_DEG || gapMs > TOOTH_GAP_MS || gapMs < 0) {
		m_haveTooth = true;
		m_lastPhase = currentPhase;
		m_lastToothNt = edgeTimestamp;
		m_angle = currentPhase;
		m_sampleCount = 0;
		m_lastBoundary = static_cast<int32_t>(m_angle * cylinders / 720);
		return;
	}
	m_lastPhase = currentPhase;
	m_lastToothNt = edgeTimestamp;
	m_angle += delta;
	// keep the float exact enough: shift every cycle back by whole cycles
	if (m_angle > 72000) {
		m_angle -= 71280;
		for (int i = 0; i < SAMPLE_COUNT; i++) {
			m_samples[i].angle -= 71280;
		}
		m_lastBoundary -= static_cast<int32_t>(71280 * cylinders / 720);
	}

	const int32_t boundary = static_cast<int32_t>(m_angle * cylinders / 720);
	if (boundary == m_lastBoundary) {
		return;
	}
	m_lastBoundary = boundary;

	m_sampleHead = (m_sampleHead + 1) % SAMPLE_COUNT;
	m_samples[m_sampleHead] = { static_cast<uint32_t>(edgeTimestamp), m_angle };
	if (m_sampleCount < SAMPLE_COUNT) {
		m_sampleCount++;
	}

	auto at = [this](int back) -> const BoundarySample& {
		return m_samples[(m_sampleHead + SAMPLE_COUNT - back) % SAMPLE_COUNT];
	};
	// firings per window
	int n = isEvenFire() ? cylinders / 2 : cylinders;
	if (n == static_cast<int>(cylinders) / 2 && m_sampleCount > static_cast<size_t>(n)) {
		const float windowMs = NT2USF(static_cast<int32_t>(static_cast<uint32_t>(edgeTimestamp) - at(n).nt)) / 1000.0f;
		if (windowMs < cfg->engineAccelMinWindowMs) {
			n = cylinders;
		}
	}
	if (m_sampleCount < 2 * n + 1) {
		return;
	}
	const auto& s2 = at(0);
	const auto& s1 = at(n);
	const auto& s0 = at(2 * n);
	const float t01 = NT2USF(static_cast<int32_t>(s1.nt - s0.nt)) / 1e6f;
	const float t12 = NT2USF(static_cast<int32_t>(s2.nt - s1.nt)) / 1e6f;
	if (t01 <= 0 || t12 <= 0) {
		return;
	}
	// deg/s / 6 = rpm
	const float rpm1 = (s1.angle - s0.angle) / t01 / 6;
	const float rpm2 = (s2.angle - s1.angle) / t12 / 6;
	// sequence lock: odd while writing, the fast callback retries a torn read
	m_isrSeq = m_isrSeq + 1;
	m_isrAccel = (rpm2 - rpm1) / ((t01 + t12) / 2);
	m_isrSampleNt = edgeTimestamp;
	m_isrWindow = static_cast<uint16_t>(720 * n / cylinders);
	m_isrSeq = m_isrSeq + 1;
}

void EngineAccelTractionControl::resetReduction() {
	m_integral = 0;
	m_hasReductionNt = false;
	engineAccelTcActive = false;
	engineAccelTcReduction = 0;
	engineAccelTcRetard = 0;
	engineAccelTcCut = 0;
}

// returns true when engineAccel holds a fresh value
bool EngineAccelTractionControl::updateDerivative(efitick_t nowNt) {
	// the trigger interrupt can preempt this read: retry until the sequence is even and unchanged
	uint32_t seq = 0;
	float raw = 0;
	efitick_t sampleNt = 0;
	uint16_t window = 0;
	bool consistent = false;
	for (int attempt = 0; attempt < 4 && !consistent; attempt++) {
		seq = m_isrSeq;
		raw = m_isrAccel;
		sampleNt = m_isrSampleNt;
		window = m_isrWindow;
		consistent = (seq % 2) == 0 && seq == m_isrSeq;
	}
	if (!consistent) {
		return false;
	}
	if (seq == m_lastSeq) {
		if (m_hasPrevious && NT2USF(nowNt - sampleNt) / 1000.0f > ENGINE_ACCEL_STALE_MS) {
			resetDerivative();
		}
		return false;
	}
	m_lastSeq = seq;
	engineAccelWindow = window;
	if (NT2USF(nowNt - sampleNt) / 1000.0f > ENGINE_ACCEL_STALE_MS) {
		return false;
	}
	const float dt = m_hasPrevious ? NT2USF(sampleNt - m_prevNt) / 1e6f : 0;
	m_hasPrevious = true;
	m_prevNt = sampleNt;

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
	if (filterHz == 0 || !m_filterPrimed || dt <= 0) {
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

	const bool fresh = updateDerivative(nowNt);
	if (!m_hasPrevious) {
		// no measurement yet, or it went stale: no reduction
		resetReduction();
	}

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
	engineAccelLimit = interpolate3d(config->engineAccelLimitTable,
		config->engineAccelGearBins, gear,
		config->engineAccelTimeBins, drag.getTimeSinceLaunch());

	if (fresh) {
		// time since the previous reduction update, at most a few fast callback periods
		const float dt = m_hasReductionNt
			? clampF(0, NT2US(nowNt - m_reductionNt) / 1e6f, 0.05f)
			: FAST_CALLBACK_PERIOD_MS / 1000.0f;
		m_hasReductionNt = true;
		m_reductionNt = nowNt;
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

#endif // EFI_LAUNCH_CONTROL && EFI_DRAG_RACE
