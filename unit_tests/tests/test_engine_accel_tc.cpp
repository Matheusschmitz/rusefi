// [tag:engine_accel_tc] see engine_accel_tc.h
#include "pch.h"

#include "engine_accel_tc.h"
#include "drag_sequencer.h"
#include "burnout.h"

namespace {

constexpr int STEP_MS = 5;

TEST(EngineAccelTc, offByDefault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_FALSE(engineConfiguration->engineAccelTcEnabled);
	EXPECT_FALSE(engineConfiguration->engineAccelTcOutsideRun);
	auto& tc = engine->module<EngineAccelTractionControl>().unmock();
	Sensor::setMockValue(SensorType::Rpm, 3000);
	tc.update(getTimeNowNt());
	advanceTimeUs(5000);
	Sensor::setMockValue(SensorType::Rpm, 4000);
	tc.update(getTimeNowNt());
	EXPECT_EQ(0, tc.engineAccel);
	EXPECT_EQ(0, tc.getSparkSkipRatio());
	EXPECT_EQ(0, tc.getTimingRetard());
}

class EngineAccelTcTest : public ::testing::Test {
protected:
	void SetUp() override {
		engineConfiguration->launchControlEnabled = true;
		engineConfiguration->launchActivationMode = LUA_LAUNCH;
		engineConfiguration->launchRpmThreshold = 0;
		engineConfiguration->launchSpeedThreshold = 30;
		engineConfiguration->launchRpm = 9000;

		engineConfiguration->dragSequencerEnabled = true;
		engineConfiguration->launchDetectSource = launch_detect_source_e::SwitchRelease;
		engineConfiguration->launchDetectDebounceMs = 0;
		engineConfiguration->launchDetectSpeed = 0;
		engineConfiguration->launchConfirmSpeed = 0;
		engineConfiguration->runMaxTime = 0;
		engineConfiguration->runEndTps = 0;
		engineConfiguration->runEndOnBrake = false;
		engineConfiguration->dragGearSource = drag_gear_source_e::Lua;

		engineConfiguration->cylindersCount = 4;
		for (int i = 0; i < MAX_CYLINDER_COUNT; i++) {
			engineConfiguration->timing_offset_cylinder[i] = 0;
		}
		engineConfiguration->engineAccelTcEnabled = true;
		engineConfiguration->engineAccelMinWindowMs = 0;
		engineConfiguration->engineAccelTcOutsideRun = false;
		engineConfiguration->engineAccelFilterHz = 0;
		engineConfiguration->engineAccelTcP = 20;
		engineConfiguration->engineAccelTcI = 0;
		engineConfiguration->engineAccelTcMaxRetard = 10;
		engineConfiguration->engineAccelTcMaxCut = 50;
		engineConfiguration->engineAccelShiftBlanking = 0;
		engineConfiguration->engineAccelMaxPhysical = 30000;
		for (int gear = 0; gear < ENGINE_ACCEL_GEAR_SIZE; gear++) {
			for (int t = 0; t < ENGINE_ACCEL_TIME_SIZE; t++) {
				engineConfiguration->engineAccelLimitTable[gear][t] = 5000;
			}
		}

		drag().onEngineStop();
		drag().luaDragGear = 1;
		tc().onEngineStop();
		engine->launchController.luaLaunchState = false;
		engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		Sensor::setMockValue(SensorType::Rpm, m_rpm);
		step();
	}

	static DragSequencer& drag() {
		return engine->module<DragSequencer>().unmock();
	}

	static EngineAccelTractionControl& tc() {
		return engine->module<EngineAccelTractionControl>().unmock();
	}

	// one fast callback period of a 60-2 crank wheel: onEnginePhase on every decoded tooth,
	// tooth edges timed exactly in ticks
	void spin() {
		const efitick_t endNt = getTimeNowNt() + US2NT(STEP_MS * 1000);
		if (m_toothNt == 0) {
			m_toothNt = getTimeNowNt();
		}
		while (true) {
			const double periodNt = US2NT(1) * 1e6 / m_rpm;
			if (m_toothNt + periodNt > endNt) {
				break;
			}
			m_toothNt += periodNt;
			m_rpm += m_accel * periodNt / US2NT(1) / 1e6;
			m_phase += 6;
			if (m_phase >= 720) {
				m_phase -= 720;
			}
			efitick_t edgeNt = static_cast<efitick_t>(m_toothNt);
			if (std::fmod(m_phase, 180.0f) == 0) {
				// firing boundary tooth: +-, -+ every second boundary so consecutive windows differ
				edgeNt += US2NT(m_jitterOnceUs + m_jitterUs * (((m_jitterCount++ / 2) % 2) ? 1 : -1));
				m_jitteredTeeth += m_jitterOnceUs != 0 ? 1 : 0;
				m_jitterOnceUs = 0;
			}
			const int toothInRev = static_cast<int>(std::fmod(m_phase, 360.0f) / 6 + 0.5f);
			if (toothInRev < 58) {
				tc().onEnginePhase(m_rpm, edgeNt, m_phase, m_phase + 6);
			}
		}
		advanceTimeUs(STEP_MS * 1000);
	}

	void step() {
		spin();
		Sensor::setMockValue(SensorType::Rpm, m_rpm);
		engine->launchController.update();
		drag().update(getTimeNowNt());
		tc().update(getTimeNowNt());
	}

	// RPM rising at rpmPerSecond for the given time
	void ramp(float rpmPerSecond, int ms) {
		m_accel = rpmPerSecond;
		for (int i = 0; i < ms / STEP_MS; i++) {
			step();
		}
	}

	void startRun() {
		engine->launchController.luaLaunchState = true;
		step();
		step();
		ASSERT_EQ(drag_state_e::Staged, drag().getState());
		engine->launchController.luaLaunchState = false;
		step();
		ASSERT_EQ(drag_state_e::Run, drag().getState());
	}

	float m_rpm = 3000;
	float m_accel = 0;
	float m_phase = 0;
	double m_toothNt = 0;
	// moves the edge of the firing boundary teeth early and late
	int m_jitterUs = 0;
	int m_jitterCount = 0;
	// moves the next firing boundary tooth once
	int m_jitterOnceUs = 0;
	int m_jitteredTeeth = 0;
	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(EngineAccelTcTest, onlyDuringRunByDefault) {
	ramp(10000, 50);
	EXPECT_NEAR(10000, tc().engineAccel, 50);
	EXPECT_FALSE(tc().engineAccelTcArmed);
	EXPECT_EQ(0, tc().getTimingRetard());

	engineConfiguration->engineAccelTcOutsideRun = true;
	ramp(10000, 10);
	EXPECT_TRUE(tc().engineAccelTcArmed);
	EXPECT_NEAR(10, tc().getTimingRetard(), 0.01);
}

// [tag:drag_ccm_budget] The boundary samples keep only the low 32 bits of the tick. A window
// spanning the 32 bit wrap must still measure the right acceleration.
TEST_F(EngineAccelTcTest, measuresAcrossTheTickWrap) {
	const efitick_t wrapNt = efitick_t(1) << 32;
	// 100 ms before the wrap
	advanceTimeUs(NT2US(wrapNt - getTimeNowNt()) - 100000);
	m_toothNt = 0;
	ramp(10000, 50);
	ASSERT_LT(getTimeNowNt(), wrapNt);
	EXPECT_NEAR(10000, tc().engineAccel, 50);
	// across the wrap and after it
	ramp(10000, 100);
	ASSERT_GT(getTimeNowNt(), wrapNt);
	EXPECT_NEAR(10000, tc().engineAccel, 50);
	EXPECT_FALSE(tc().engineAccelNoiseFault);
}

TEST_F(EngineAccelTcTest, retardFirstThenCut) {
	startRun();
	// below the limit: nothing
	ramp(4000, 50);
	EXPECT_TRUE(tc().engineAccelTcArmed);
	EXPECT_NEAR(5000, tc().engineAccelLimit, 0.01);
	EXPECT_FALSE(tc().engineAccelTcActive);

	// 2500 rpm/s above: P 20 %/1000 -> 50 % -> half of the maximum retard
	ramp(7500, 50);
	EXPECT_NEAR(50, tc().engineAccelTcReduction, 0.5);
	EXPECT_NEAR(5, tc().getTimingRetard(), 0.05);
	EXPECT_EQ(0, tc().getSparkSkipRatio());

	// 7500 rpm/s above: 150 % -> full retard and half of the maximum cut
	ramp(12500, 50);
	EXPECT_NEAR(150, tc().engineAccelTcReduction, 0.5);
	EXPECT_NEAR(10, tc().getTimingRetard(), 0.01);
	EXPECT_NEAR(0.25, tc().getSparkSkipRatio(), 0.005);

	// saturated at 200 %
	ramp(25000, 20);
	EXPECT_NEAR(0.5, tc().getSparkSkipRatio(), 1e-4);
}

TEST_F(EngineAccelTcTest, cutAndTimingGoThroughTheArbiter) {
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	engineConfiguration->useHardSkipInTraction = false;
	startRun();
	ramp(12500, 50);
	ASSERT_NEAR(0.25, tc().getSparkSkipRatio(), 0.005);

	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(0.25, engine->softSparkLimiter.getTargetSkipRatio(), 0.005);
	EXPECT_EQ(0, engine->hardSparkLimiter.getTargetSkipRatio());
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::EngineAccel), engine->engineState.torqueReductionSparkCutOwner);

	EXPECT_NEAR(10, getRunningAdvance(3000, 50), 0.05);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::EngineAccel), engine->engineState.torqueReductionTimingOwner);

	engineConfiguration->useHardSkipInTraction = true;
	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(0.25, engine->hardSparkLimiter.getTargetSkipRatio(), 0.005);
}

TEST_F(EngineAccelTcTest, integralGrowsAndDecays) {
	engineConfiguration->engineAccelTcP = 0;
	engineConfiguration->engineAccelTcI = 100;
	startRun();
	// 1000 rpm/s above for 0.5 s: 100 %/s -> 50 %
	// the estimate settles after about two 360 degree windows
	ramp(6000, 500);
	EXPECT_NEAR(50, tc().engineAccelTcReduction, 4);
	// 1000 rpm/s below for 0.25 s: back to about 25 %
	ramp(4000, 250);
	EXPECT_NEAR(25, tc().engineAccelTcReduction, 2);
	ramp(4000, 500);
	EXPECT_EQ(0, tc().engineAccelTcReduction);
}

TEST_F(EngineAccelTcTest, limitByGearAndTime) {
	engineConfiguration->engineAccelLimitTable[1][0] = 2000;
	engineConfiguration->engineAccelLimitTable[1][1] = 4000;
	drag().luaDragGear = 2;
	startRun();
	// time since launch close to 0
	EXPECT_NEAR(2000, tc().engineAccelLimit, 100);
	ramp(0, 120);
	// between the 0 and 0.25 s bins
	EXPECT_NEAR(2000 + 2000 * drag().getTimeSinceLaunch() / 0.25f, tc().engineAccelLimit, 1);
	EXPECT_GT(tc().engineAccelLimit, 2500);
}

TEST_F(EngineAccelTcTest, unknownGearUsesTheFallback) {
	engineConfiguration->dragGearFallback = 3;
	engineConfiguration->engineAccelLimitTable[2][0] = 1234;
	engineConfiguration->engineAccelLimitTable[2][1] = 1234;
	engineConfiguration->dragGearSource = drag_gear_source_e::Detected;
	Sensor::setMockValue(SensorType::DetectedGear, 0);
	startRun();
	EXPECT_EQ(3, drag().getDragGear());
	EXPECT_NEAR(1234, tc().engineAccelLimit, 0.01);
}

TEST_F(EngineAccelTcTest, shiftBlanking) {
	engineConfiguration->engineAccelShiftBlanking = 100;
	startRun();
	ramp(10000, 150);
	ASSERT_TRUE(tc().engineAccelTcActive);

	// gear change
	drag().luaDragGear = 2;
	ramp(10000, 50);
	EXPECT_TRUE(tc().engineAccelTcBlanking);
	EXPECT_EQ(0, tc().getTimingRetard());
	ramp(10000, 60);
	EXPECT_FALSE(tc().engineAccelTcBlanking);
	EXPECT_TRUE(tc().engineAccelTcActive);

	// while the flat shift is active, and for the blanking time after it
	engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = true;
	ramp(10000, 200);
	EXPECT_TRUE(tc().engineAccelTcBlanking);
	engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = false;
	ramp(10000, 50);
	EXPECT_TRUE(tc().engineAccelTcBlanking);
	ramp(10000, 60);
	EXPECT_FALSE(tc().engineAccelTcBlanking);
}

TEST_F(EngineAccelTcTest, noisyTeethLatchAFault) {
	// at 3000 rpm a 360 degree window is 20 ms: 100 us moves a window speed by 0.5 % or 15 rpm
	engineConfiguration->engineAccelMaxPhysical = 3000;
	startRun();
	ramp(0, 60);
	// one late firing boundary tooth, still before the next tooth: the sample using it as the
	// middle of the two windows reads about 4200 rpm/s and is discarded, no fault
	m_jitterOnceUs = 250;
	int maxDiscard = 0;
	for (int i = 0; i < 20; i++) {
		step();
		maxDiscard = std::max<int>(maxDiscard, tc().engineAccelDiscardCount);
	}
	ASSERT_EQ(1, m_jitteredTeeth);
	EXPECT_EQ(1, maxDiscard);
	EXPECT_FALSE(tc().engineAccelNoiseFault);
	EXPECT_EQ(0, tc().engineAccelDiscardCount);

	// a noisy signal, about +-5000 rpm/s: ten discarded samples in a row latch the fault
	m_jitterUs = 150;
	ramp(0, 200);
	EXPECT_TRUE(tc().engineAccelNoiseFault);
	m_jitterUs = 0;
	ramp(12500, 50);
	EXPECT_FALSE(tc().engineAccelTcArmed);
	EXPECT_EQ(0, tc().getTimingRetard());

	tc().onEngineStop();
	EXPECT_FALSE(tc().engineAccelNoiseFault);
}

TEST_F(EngineAccelTcTest, invalidRpmDisables) {
	startRun();
	ramp(12500, 50);
	ASSERT_TRUE(tc().engineAccelTcActive);
	Sensor::resetMockValue(SensorType::Rpm);
	advanceTimeUs(STEP_MS * 1000);
	tc().update(getTimeNowNt());
	EXPECT_TRUE(tc().engineAccelRpmInvalid);
	EXPECT_FALSE(tc().engineAccelTcActive);
	EXPECT_EQ(0, tc().getSparkSkipRatio());
	EXPECT_EQ(0, tc().engineAccel);
}

TEST_F(EngineAccelTcTest, suspendedDuringBurnout) {
	engineConfiguration->engineAccelTcOutsideRun = true;
	engineConfiguration->burnoutEnabled = true;
	engineConfiguration->burnoutActivationMode = burnout_activation_e::Lua;
	engineConfiguration->burnoutRpm = 9000;
	engineConfiguration->burnoutMaxSpeed = 40;
	engineConfiguration->burnoutMinClt = 0;
	engineConfiguration->burnoutMaxTime = 0;
	Sensor::setMockValue(SensorType::Clt, 85);
	auto& burnout = engine->module<BurnoutController>().unmock();
	burnout.luaBurnoutRequest = true;
	burnout.update(getTimeNowNt());
	ASSERT_TRUE(burnout.isActive());
	ramp(12500, 50);
	EXPECT_FALSE(tc().engineAccelTcArmed);
	EXPECT_EQ(0, tc().getTimingRetard());
	burnout.luaBurnoutRequest = false;
}

// [tag:engine_accel_tc] A launch as the ECU sees it: a 60-2 crank wheel calls onEnginePhase on
// every decoded tooth and the cycle RPM sensor changes once per 720 degrees. The tyre breaks
// away at 12000 rpm/s.
TEST_F(EngineAccelTcTest, tyreSpinWithRealisticRpmSignals) {
	engineConfiguration->cylindersCount = 4;
	engineConfiguration->engineAccelFilterHz = 25;
	startRun();

	double rpm = 5000;
	float phase = 0;
	const efitick_t startNt = getTimeNowNt();
	double toothNt = startNt;
	efitick_t cycleStartNt = startNt;
	efitick_t nextStepNt = startNt + US2NT(STEP_MS * 1000);
	const double accel = 12000;
	float minSeen = 1e6;
	float maxSeen = 0;
	while (toothNt < startNt + US2NT(300000)) {
		// one tooth: 6 degrees
		const double periodNt = US2NT(1) * 1e6 / rpm;
		toothNt += periodNt;
		rpm += accel * periodNt / US2NT(1) / 1e6;
		while (getTimeNowNt() < static_cast<efitick_t>(toothNt)) {
			advanceTimeUs(1);
		}
		phase += 6;
		if (phase >= 720) {
			phase -= 720;
			Sensor::setMockValue(SensorType::Rpm, 120e6f / NT2US(static_cast<efitick_t>(toothNt) - cycleStartNt));
			cycleStartNt = static_cast<efitick_t>(toothNt);
		}
		const int toothInRev = static_cast<int>(std::fmod(phase, 360.0f) / 6 + 0.5f);
		if (toothInRev < 58) {
			tc().onEnginePhase(rpm, static_cast<efitick_t>(toothNt), phase, phase + 6);
		}
		if (getTimeNowNt() >= nextStepNt) {
			nextStepNt += US2NT(STEP_MS * 1000);
			engine->launchController.update();
			drag().update(getTimeNowNt());
			tc().update(getTimeNowNt());
			if (getTimeNowNt() > startNt + US2NT(100000)) {
				minSeen = std::min(minSeen, tc().engineAccel);
				maxSeen = std::max(maxSeen, tc().engineAccel);
			}
		}
	}
	EXPECT_TRUE(tc().engineAccelTcArmed);
	// measured from the crank teeth over 360 degree windows, not from the staircase cycle RPM
	EXPECT_EQ(360, tc().engineAccelWindow);
	EXPECT_NEAR(12000, minSeen, 300);
	EXPECT_NEAR(12000, maxSeen, 300);
	EXPECT_EQ(0, tc().engineAccelDiscardCount);
	EXPECT_TRUE(tc().engineAccelTcActive);
}

// [tag:engine_accel_tc] 360 degrees only for even fire engines with an even cylinder count
TEST_F(EngineAccelTcTest, windowFollowsTheFiringPattern) {
	engineConfiguration->engineAccelTcOutsideRun = true;
	ramp(8000, 100);
	EXPECT_EQ(360, tc().engineAccelWindow);
	EXPECT_NEAR(8000, tc().engineAccel, 50);

	// odd fire: the cycle repeats only every 720 degrees
	engineConfiguration->timing_offset_cylinder[1] = 30;
	ramp(8000, 150);
	EXPECT_EQ(720, tc().engineAccelWindow);
	EXPECT_NEAR(8000, tc().engineAccel, 50);
	engineConfiguration->timing_offset_cylinder[1] = 0;

	// odd cylinder count
	engineConfiguration->cylindersCount = 3;
	ramp(8000, 150);
	EXPECT_EQ(720, tc().engineAccelWindow);
	EXPECT_NEAR(8000, tc().engineAccel, 50);
	engineConfiguration->cylindersCount = 4;

	// a 360 degree window shorter than engineAccelMinWindowMs: about 13 ms at 4600 rpm
	engineConfiguration->engineAccelMinWindowMs = 15;
	ramp(8000, 100);
	EXPECT_EQ(720, tc().engineAccelWindow);
	EXPECT_NEAR(8000, tc().engineAccel, 50);
	// now about 7800 rpm, 360 degrees take 7.7 ms
	engineConfiguration->engineAccelMinWindowMs = 5;
	ramp(8000, 100);
	EXPECT_EQ(360, tc().engineAccelWindow);
}

// no firing sample for 100 ms: the measurement restarts
TEST_F(EngineAccelTcTest, staleSamplesReset) {
	engineConfiguration->engineAccelTcOutsideRun = true;
	ramp(8000, 100);
	ASSERT_NEAR(8000, tc().engineAccel, 50);
	for (int i = 0; i < 25; i++) {
		// the RPM sensor stays valid but no tooth arrives
		advanceTimeUs(STEP_MS * 1000);
		tc().update(getTimeNowNt());
	}
	EXPECT_EQ(0, tc().engineAccel);
	EXPECT_EQ(0, tc().engineAccelWindow);
	EXPECT_FALSE(tc().engineAccelTcActive);
}

} // namespace
