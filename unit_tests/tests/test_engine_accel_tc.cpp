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

		engineConfiguration->engineAccelTcEnabled = true;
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

	void step() {
		advanceTimeUs(STEP_MS * 1000);
		Sensor::setMockValue(SensorType::Rpm, m_rpm);
		engine->launchController.update();
		drag().update(getTimeNowNt());
		tc().update(getTimeNowNt());
	}

	// RPM rising at rpmPerSecond for the given time
	void ramp(float rpmPerSecond, int ms) {
		for (int i = 0; i < ms / STEP_MS; i++) {
			m_rpm += rpmPerSecond * STEP_MS / 1000.0f;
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
	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(EngineAccelTcTest, onlyDuringRunByDefault) {
	ramp(10000, 50);
	EXPECT_NEAR(10000, tc().engineAccel, 1);
	EXPECT_FALSE(tc().engineAccelTcArmed);
	EXPECT_EQ(0, tc().getTimingRetard());

	engineConfiguration->engineAccelTcOutsideRun = true;
	ramp(10000, 10);
	EXPECT_TRUE(tc().engineAccelTcArmed);
	EXPECT_NEAR(10, tc().getTimingRetard(), 0.01);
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
	ramp(6000, 500);
	EXPECT_NEAR(50, tc().engineAccelTcReduction, 2);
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

TEST_F(EngineAccelTcTest, noisyRpmLatchesAFault) {
	startRun();
	ramp(4000, 20);
	// a single jump is discarded
	m_rpm += 1000;
	step();
	EXPECT_EQ(1, tc().engineAccelDiscardCount);
	EXPECT_FALSE(tc().engineAccelNoiseFault);
	ramp(4000, 10);
	EXPECT_EQ(0, tc().engineAccelDiscardCount);

	// ten in a row latch the fault
	for (int i = 0; i < 10; i++) {
		m_rpm += (i % 2 == 0) ? 1000 : -1000;
		step();
	}
	EXPECT_TRUE(tc().engineAccelNoiseFault);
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

	float rpm = 5000;
	float phase = 0;
	float cycleStartUs = 0;
	float nowUs = 0;
	float nextStepUs = STEP_MS * 1000;
	const float accel = 12000;
	float maxSeen = 0;
	while (nowUs < 300000) {
		// one tooth: 6 degrees
		const float dtUs = 1e6f / rpm;
		nowUs += dtUs;
		rpm += accel * dtUs / 1e6f;
		advanceTimeUs(dtUs);
		phase += 6;
		if (phase >= 720) {
			phase -= 720;
			Sensor::setMockValue(SensorType::Rpm, 120e6f / (nowUs - cycleStartUs));
			cycleStartUs = nowUs;
		}
		const int toothInRev = static_cast<int>(std::fmod(phase, 360.0f) / 6 + 0.5f);
		if (toothInRev < 58) {
			tc().onEnginePhase(rpm, getTimeNowNt(), phase, phase + 6);
		}
		if (nowUs >= nextStepUs) {
			nextStepUs += STEP_MS * 1000;
			engine->launchController.update();
			drag().update(getTimeNowNt());
			tc().update(getTimeNowNt());
			if (nowUs > 100000) {
				maxSeen = std::max(maxSeen, std::abs(tc().engineAccel));
			}
		}
	}
	EXPECT_TRUE(tc().engineAccelTcArmed);
	// current behavior: the staircase cycle RPM gives 5 ms derivative steps above
	// engineAccelMaxPhysical, they are discarded, and the zeros in between read as no acceleration
	EXPECT_LT(maxSeen, 1000);
	EXPECT_FALSE(tc().engineAccelTcActive);
}

} // namespace
