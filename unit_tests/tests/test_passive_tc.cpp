// [tag:passive_tc] see passive_tc.h
#include "pch.h"

#include "passive_tc.h"
#include "drag_sequencer.h"

namespace {

constexpr int STEP_MS = 5;

class PassiveTcTest : public ::testing::Test {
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

		engineConfiguration->passiveTcEnabled = true;
		engineConfiguration->passiveTcSource = passive_tc_source_e::TablesOnly;
		engineConfiguration->passiveTcBand = 200;
		engineConfiguration->passiveTcP = 20;
		engineConfiguration->passiveTcMaxRetard = 10;
		engineConfiguration->passiveTcMaxCut = 50;
		engineConfiguration->passiveTcRecoveryRate = 0;
		for (int i = 0; i < PASSIVE_TC_CURVE_SIZE; i++) {
			engineConfiguration->passiveTcCurveRpm[i] = 5000;
			engineConfiguration->passiveTcCurveShaft[i] = 2000;
		}

		drag().onEngineStop();
		drag().luaDragGear = 1;
		ptc().onEngineStop();
		engine->launchController.luaLaunchState = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		Sensor::setMockValue(SensorType::Rpm, 3000);
		step(STEP_MS);
	}

	static DragSequencer& drag() {
		return engine->module<DragSequencer>().unmock();
	}

	static PassiveTractionControl& ptc() {
		return engine->module<PassiveTractionControl>().unmock();
	}

	void step(int ms) {
		advanceTimeUs(ms * 1000);
		engine->launchController.update();
		drag().update(getTimeNowNt());
		ptc().update(getTimeNowNt());
	}

	void wait(int ms) {
		for (int i = 0; i < ms / STEP_MS; i++) {
			step(STEP_MS);
		}
	}

	void startRun() {
		engine->launchController.luaLaunchState = true;
		step(STEP_MS);
		step(STEP_MS);
		ASSERT_EQ(drag_state_e::Staged, drag().getState());
		engine->launchController.luaLaunchState = false;
		step(STEP_MS);
		ASSERT_EQ(drag_state_e::Run, drag().getState());
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST(PassiveTc, offByDefault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_FALSE(engineConfiguration->passiveTcEnabled);
	EXPECT_EQ(passive_tc_source_e::TablesOnly, engineConfiguration->passiveTcSource);
	auto& ptc = engine->module<PassiveTractionControl>().unmock();
	ptc.update(getTimeNowNt());
	EXPECT_FALSE(ptc.passiveTcArmed);
	EXPECT_EQ(0, ptc.getSparkSkipRatio());
	EXPECT_EQ(0, ptc.getTimingAdder());
}

TEST_F(PassiveTcTest, onlyDuringRun) {
	setTable(engineConfiguration->passiveTcTimingTable, -4);
	setTable(engineConfiguration->passiveTcCutTable, 30);
	step(STEP_MS);
	EXPECT_FALSE(ptc().passiveTcArmed);
	EXPECT_EQ(0, ptc().getTimingAdder());
	EXPECT_EQ(0, ptc().getSparkSkipRatio());

	startRun();
	EXPECT_TRUE(ptc().passiveTcArmed);
	EXPECT_NEAR(-4, ptc().getTimingAdder(), 1e-4);
	EXPECT_NEAR(0.3, ptc().getSparkSkipRatio(), 1e-4);
}

TEST_F(PassiveTcTest, tablesByGearAndTime) {
	// gear 2 row: 0 s -> -6 deg / 40 %, 0.25 s -> -2 deg / 20 %
	engineConfiguration->passiveTcTimingTable[1][0] = -6;
	engineConfiguration->passiveTcTimingTable[1][1] = -2;
	engineConfiguration->passiveTcCutTable[1][0] = 40;
	engineConfiguration->passiveTcCutTable[1][1] = 20;
	drag().luaDragGear = 2;
	startRun();
	wait(120);
	const float t = drag().getTimeSinceLaunch();
	ASSERT_GT(t, 0.1);
	ASSERT_LT(t, 0.25);
	EXPECT_NEAR(-6 + 4 * t / 0.25f, ptc().getTimingAdder(), 0.01);
	EXPECT_NEAR((40 - 20 * t / 0.25f) / 100, ptc().getSparkSkipRatio(), 0.001);
}

TEST_F(PassiveTcTest, fallbackGearForTheTables) {
	engineConfiguration->dragGearSource = drag_gear_source_e::Detected;
	engineConfiguration->dragGearFallback = 3;
	Sensor::setMockValue(SensorType::DetectedGear, 0);
	engineConfiguration->passiveTcCutTable[2][0] = 25;
	engineConfiguration->passiveTcCutTable[2][1] = 25;
	startRun();
	EXPECT_EQ(3, drag().getDragGear());
	EXPECT_NEAR(0.25, ptc().getSparkSkipRatio(), 1e-4);
}

TEST_F(PassiveTcTest, throughTheArbiterAndTiming) {
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	engineConfiguration->useHardSkipInTraction = true;
	setTable(engineConfiguration->passiveTcTimingTable, -4);
	setTable(engineConfiguration->passiveTcCutTable, 30);
	startRun();

	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(0.3, engine->hardSparkLimiter.getTargetSkipRatio(), 1e-4);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::PassiveTraction), engine->engineState.torqueReductionSparkCutOwner);

	EXPECT_NEAR(16, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::PassiveTraction), engine->engineState.torqueReductionTimingOwner);
}

TEST_F(PassiveTcTest, engineRpmCurve) {
	engineConfiguration->passiveTcSource = passive_tc_source_e::EngineRpm;
	startRun();
	// within the band
	Sensor::setMockValue(SensorType::Rpm, 5200);
	step(STEP_MS);
	EXPECT_NEAR(5000, ptc().passiveTcRpmTarget, 1e-3);
	EXPECT_EQ(0, ptc().passiveTcReduction);
	EXPECT_FALSE(ptc().passiveTcActive);

	// 250 rpm above the band: 20 % per 100 rpm -> 50 % -> half of the maximum retard
	Sensor::setMockValue(SensorType::Rpm, 5450);
	step(STEP_MS);
	EXPECT_NEAR(250, ptc().passiveTcExcess, 1e-3);
	EXPECT_NEAR(50, ptc().passiveTcReduction, 1e-3);
	EXPECT_NEAR(-5, ptc().getTimingAdder(), 1e-3);
	EXPECT_EQ(0, ptc().getSparkSkipRatio());

	// 750 rpm above: 150 % -> full retard and half of the maximum cut
	Sensor::setMockValue(SensorType::Rpm, 5950);
	step(STEP_MS);
	EXPECT_NEAR(-10, ptc().getTimingAdder(), 1e-3);
	EXPECT_NEAR(0.25, ptc().getSparkSkipRatio(), 1e-4);
	EXPECT_TRUE(ptc().passiveTcActive);
}

TEST_F(PassiveTcTest, tableAndCurveCutsAddUp) {
	engineConfiguration->passiveTcSource = passive_tc_source_e::EngineRpm;
	setTable(engineConfiguration->passiveTcCutTable, 80);
	startRun();
	Sensor::setMockValue(SensorType::Rpm, 6200);
	step(STEP_MS);
	// 80 % + 50 % curve cut, limited to 100 %
	EXPECT_NEAR(1, ptc().getSparkSkipRatio(), 1e-4);
}

TEST_F(PassiveTcTest, recoveryRate) {
	engineConfiguration->passiveTcSource = passive_tc_source_e::EngineRpm;
	engineConfiguration->passiveTcRecoveryRate = 200;
	startRun();
	Sensor::setMockValue(SensorType::Rpm, 5950);
	step(STEP_MS);
	EXPECT_NEAR(150, ptc().passiveTcReduction, 1e-3);
	// back under the curve: returns at 200 %/s
	Sensor::setMockValue(SensorType::Rpm, 4000);
	wait(250);
	EXPECT_NEAR(100, ptc().passiveTcReduction, 1);
	wait(500);
	EXPECT_NEAR(0, ptc().passiveTcReduction, 1e-3);
}

TEST_F(PassiveTcTest, outputShaftCurveAndInvalidShaft) {
	engineConfiguration->passiveTcSource = passive_tc_source_e::OutputShaft;
	startRun();
	Sensor::setMockValue(SensorType::OutputShaftSpeed, 2450);
	step(STEP_MS);
	EXPECT_NEAR(2000, ptc().passiveTcShaftTarget, 1e-3);
	EXPECT_NEAR(50, ptc().passiveTcReduction, 1e-3);

	// invalid shaft speed: the shaft curve stops, flagged
	Sensor::setInvalidMockValue(SensorType::OutputShaftSpeed);
	Sensor::setMockValue(SensorType::Rpm, 9000);
	step(STEP_MS);
	EXPECT_TRUE(ptc().passiveTcShaftInvalid);
	EXPECT_EQ(0, ptc().passiveTcReduction);

	// Both continues with engine RPM
	engineConfiguration->passiveTcSource = passive_tc_source_e::Both;
	Sensor::setMockValue(SensorType::Rpm, 5450);
	step(STEP_MS);
	EXPECT_TRUE(ptc().passiveTcShaftInvalid);
	EXPECT_NEAR(50, ptc().passiveTcReduction, 1e-3);

	// Both with a valid shaft: the larger excess
	Sensor::setMockValue(SensorType::OutputShaftSpeed, 2700);
	step(STEP_MS);
	EXPECT_FALSE(ptc().passiveTcShaftInvalid);
	EXPECT_NEAR(500, ptc().passiveTcExcess, 1e-3);
	Sensor::resetMockValue(SensorType::OutputShaftSpeed);
}

TEST_F(PassiveTcTest, unconfirmedLaunchStillActs) {
	engineConfiguration->launchConfirmSpeed = 5;
	engineConfiguration->launchRejectUnconfirmed = false;
	Sensor::setInvalidMockValue(SensorType::VehicleSpeed);
	setTable(engineConfiguration->passiveTcCutTable, 30);
	engineConfiguration->launchSpeedThreshold = 0;
	engine->launchController.luaLaunchState = true;
	step(STEP_MS);
	step(STEP_MS);
	engine->launchController.luaLaunchState = false;
	step(STEP_MS);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_TRUE(drag().launchUnconfirmed);
	EXPECT_TRUE(ptc().passiveTcArmed);
	EXPECT_NEAR(0.3, ptc().getSparkSkipRatio(), 1e-4);
}

} // namespace
