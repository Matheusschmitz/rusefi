// [tag:active_tc] see active_tc.h
#include "pch.h"

#include "active_tc.h"
#include "passive_tc.h"
#include "drag_sequencer.h"
#include "burnout.h"

namespace {

constexpr int STEP_MS = 5;

class ActiveTcTest : public ::testing::Test {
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

		engineConfiguration->activeTcEnabled = true;
		engineConfiguration->activeTcOutsideRun = false;
		engineConfiguration->activeTcSlipInverted = false;
		engineConfiguration->activeTcMinSpeed = 10;
		engineConfiguration->activeTcP = 10;
		engineConfiguration->activeTcI = 0;
		engineConfiguration->activeTcD = 0;
		engineConfiguration->activeTcMaxRetard = 10;
		engineConfiguration->activeTcMaxCut = 50;
		engineConfiguration->activeTcRecoveryRate = 0;
		setTable(engineConfiguration->activeTcTargetTable, 10);

		drag().onEngineStop();
		drag().luaDragGear = 1;
		atc().onEngineStop();
		atc().resetLua();
		engine->launchController.luaLaunchState = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		Sensor::setMockValue(SensorType::Rpm, 3000);
		Sensor::setMockValue(SensorType::WheelSlipRatio, 1.0);
		step(STEP_MS);
	}

	static DragSequencer& drag() {
		return engine->module<DragSequencer>().unmock();
	}

	static ActiveTractionControl& atc() {
		return engine->module<ActiveTractionControl>().unmock();
	}

	void step(int ms) {
		advanceTimeUs(ms * 1000);
		engine->launchController.update();
		drag().update(getTimeNowNt());
		atc().update(getTimeNowNt());
	}

	void wait(int ms) {
		for (int i = 0; i < ms / STEP_MS; i++) {
			step(STEP_MS);
		}
	}

	// the run starts standing, then the car moves
	void startRun() {
		engine->launchController.luaLaunchState = true;
		step(STEP_MS);
		step(STEP_MS);
		ASSERT_EQ(drag_state_e::Staged, drag().getState());
		engine->launchController.luaLaunchState = false;
		step(STEP_MS);
		ASSERT_EQ(drag_state_e::Run, drag().getState());
		Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	}

	void slip(float percent) {
		Sensor::setMockValue(SensorType::WheelSlipRatio, 1 + percent / 100);
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST(ActiveTc, offByDefault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_FALSE(engineConfiguration->activeTcEnabled);
	auto& atc = engine->module<ActiveTractionControl>().unmock();
	Sensor::setMockValue(SensorType::WheelSlipRatio, 2);
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	atc.update(getTimeNowNt());
	EXPECT_FALSE(atc.activeTcArmed);
	EXPECT_EQ(0, atc.getSparkSkipRatio());
	EXPECT_EQ(0, atc.getTimingRetard());
}

TEST_F(ActiveTcTest, onlyDuringRunByDefault) {
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	slip(15);
	step(STEP_MS);
	EXPECT_FALSE(atc().activeTcArmed);
	EXPECT_NEAR(15, atc().activeTcSlip, 1e-3);
	EXPECT_EQ(0, atc().getTimingRetard());

	engineConfiguration->activeTcOutsideRun = true;
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcArmed);
	EXPECT_NEAR(5, atc().getTimingRetard(), 1e-3);
}

TEST_F(ActiveTcTest, retardFirstThenCut) {
	startRun();
	// at the target: nothing
	slip(9.9);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcArmed);
	EXPECT_NEAR(10, atc().activeTcTarget, 1e-3);
	EXPECT_FALSE(atc().activeTcActive);

	// 5 % over: P 10 -> 50 %
	slip(15);
	step(STEP_MS);
	EXPECT_NEAR(50, atc().activeTcReduction, 1e-3);
	EXPECT_NEAR(5, atc().getTimingRetard(), 1e-3);
	EXPECT_EQ(0, atc().getSparkSkipRatio());

	// 15 % over: 150 % -> full retard and half of the maximum cut
	slip(25);
	step(STEP_MS);
	EXPECT_NEAR(10, atc().getTimingRetard(), 1e-3);
	EXPECT_NEAR(0.25, atc().getSparkSkipRatio(), 1e-4);
}

TEST_F(ActiveTcTest, invertedRatio) {
	engineConfiguration->activeTcSlipInverted = true;
	startRun();
	// undriven / driven = 1 / 1.15
	Sensor::setMockValue(SensorType::WheelSlipRatio, 1 / 1.15f);
	step(STEP_MS);
	EXPECT_NEAR(15, atc().activeTcSlip, 1e-3);
	EXPECT_NEAR(50, atc().activeTcReduction, 0.01);

	// zero cannot be inverted: invalid
	Sensor::setMockValue(SensorType::WheelSlipRatio, 0);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcSlipInvalid);
	EXPECT_FALSE(atc().activeTcArmed);
	EXPECT_EQ(0, atc().getTimingRetard());
}

TEST_F(ActiveTcTest, invalidSlipAndLowSpeedDisable) {
	startRun();
	slip(25);
	step(STEP_MS);
	ASSERT_TRUE(atc().activeTcActive);

	Sensor::setInvalidMockValue(SensorType::WheelSlipRatio);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcSlipInvalid);
	EXPECT_FALSE(atc().activeTcActive);
	EXPECT_EQ(0, atc().getSparkSkipRatio());

	slip(25);
	Sensor::setMockValue(SensorType::VehicleSpeed, 5);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcBelowMinSpeed);
	EXPECT_FALSE(atc().activeTcActive);

	Sensor::setInvalidMockValue(SensorType::VehicleSpeed);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcBelowMinSpeed);

	Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	step(STEP_MS);
	EXPECT_TRUE(atc().activeTcActive);
}

TEST_F(ActiveTcTest, targetByGearAndSpeedAndKnob) {
	// gear 2: 6 % at 30 kph, 12 % at 60 kph
	engineConfiguration->activeTcTargetTable[1][1] = 6;
	engineConfiguration->activeTcTargetTable[1][2] = 12;
	drag().luaDragGear = 2;
	startRun();
	Sensor::setMockValue(SensorType::VehicleSpeed, 45);
	step(STEP_MS);
	EXPECT_NEAR(9, atc().activeTcTarget, 1e-3);

	atc().setKnob(50);
	step(STEP_MS);
	EXPECT_NEAR(4.5, atc().activeTcTarget, 1e-3);
	EXPECT_NEAR(50, atc().activeTcKnob, 1e-3);

	// a script reload restores the full target (and clears the Lua gear)
	engine->resetLua();
	drag().luaDragGear = 2;
	step(STEP_MS);
	EXPECT_NEAR(9, atc().activeTcTarget, 1e-3);
}

TEST_F(ActiveTcTest, integralAndDerivative) {
	engineConfiguration->activeTcP = 0;
	engineConfiguration->activeTcI = 20;
	startRun();
	// 5 % over for 0.5 s: 20 x 5 x 0.5 = 50 %
	slip(15);
	wait(500);
	EXPECT_NEAR(50, atc().activeTcReduction, 1);
	// back under the target: decays
	slip(5);
	wait(250);
	EXPECT_NEAR(25, atc().activeTcReduction, 1);

	engineConfiguration->activeTcI = 0;
	engineConfiguration->activeTcD = 10;
	atc().onEngineStop();
	slip(5);
	step(STEP_MS);
	// slip rising 1 % per 5 ms = 200 %/s -> 10 x 2 = 20 %
	slip(6);
	step(STEP_MS);
	EXPECT_NEAR(20, atc().activeTcReduction, 0.01);
}

TEST_F(ActiveTcTest, recoveryRate) {
	engineConfiguration->activeTcRecoveryRate = 400;
	startRun();
	slip(25);
	step(STEP_MS);
	EXPECT_NEAR(150, atc().activeTcReduction, 1e-3);
	slip(0);
	wait(125);
	EXPECT_NEAR(100, atc().activeTcReduction, 1);
	wait(300);
	EXPECT_EQ(0, atc().activeTcReduction);
}

TEST_F(ActiveTcTest, replacesTheOpenLoopTablesAndUsesTheArbiter) {
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	engineConfiguration->useHardSkipInTraction = false;
	setTable(engineConfiguration->tractionControlTimingDrop, -4);
	setTable(engineConfiguration->tractionControlIgnitionSkip, 50);
	startRun();
	slip(25);
	step(STEP_MS);

	EXPECT_NEAR(10, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_EQ(0, engine->ignitionState.tractionAdvanceDrop);
	EXPECT_EQ(0, engine->engineState.tractionControlSparkSkip);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::ActiveTraction), engine->engineState.torqueReductionTimingOwner);
	EXPECT_NEAR(0.25, engine->softSparkLimiter.getTargetSkipRatio(), 1e-4);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::ActiveTraction), engine->engineState.torqueReductionSparkCutOwner);

	// disabled: the open loop tables are back
	engineConfiguration->activeTcEnabled = false;
	step(STEP_MS);
	EXPECT_NEAR(16, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_NEAR(0.5, engine->engineState.tractionControlSparkSkip, 1e-4);
}

// [tag:drag_traction_max] passive table and closed loop together: the larger request wins
TEST_F(ActiveTcTest, withPassiveTheLargerRequestWins) {
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	engineConfiguration->useHardSkipInTraction = false;
	engineConfiguration->passiveTcEnabled = true;
	engineConfiguration->passiveTcSource = passive_tc_source_e::TablesOnly;
	setTable(engineConfiguration->passiveTcTimingTable, -4);
	setTable(engineConfiguration->passiveTcCutTable, 30);
	auto& ptc = engine->module<PassiveTractionControl>().unmock();
	startRun();

	// no slip: the passive table alone
	slip(10);
	step(STEP_MS);
	ptc.update(getTimeNowNt());
	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(16, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_NEAR(0.3, engine->softSparkLimiter.getTargetSkipRatio(), 1e-4);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::PassiveTraction), engine->engineState.torqueReductionSparkCutOwner);

	// 6 points above the target: 60 % -> 6 degrees, more than the table, no active cut yet
	slip(16);
	step(STEP_MS);
	ptc.update(getTimeNowNt());
	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(14, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::ActiveTraction), engine->engineState.torqueReductionTimingOwner);
	EXPECT_NEAR(0.3, engine->softSparkLimiter.getTargetSkipRatio(), 1e-4);

	// 18 points above: 180 % -> full retard and a 40 % cut, more than the table's 30 %
	slip(28);
	step(STEP_MS);
	ptc.update(getTimeNowNt());
	engine->engineState.updateSparkSkip();
	EXPECT_NEAR(10, getRunningAdvance(3000, 50), 1e-3);
	EXPECT_NEAR(0.4, engine->softSparkLimiter.getTargetSkipRatio(), 1e-4);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::ActiveTraction), engine->engineState.torqueReductionSparkCutOwner);

	// a positive passive value is an advance from the table and still adds
	setTable(engineConfiguration->passiveTcTimingTable, 2);
	slip(10);
	step(STEP_MS);
	ptc.update(getTimeNowNt());
	EXPECT_NEAR(22, getRunningAdvance(3000, 50), 1e-3);
}

TEST_F(ActiveTcTest, suspendedDuringBurnout) {
	engineConfiguration->activeTcOutsideRun = true;
	engineConfiguration->burnoutEnabled = true;
	engineConfiguration->burnoutActivationMode = burnout_activation_e::Lua;
	engineConfiguration->burnoutRpm = 9000;
	engineConfiguration->burnoutMaxSpeed = 0;
	engineConfiguration->burnoutMinClt = 0;
	engineConfiguration->burnoutMaxTime = 0;
	Sensor::setMockValue(SensorType::Clt, 85);
	Sensor::setMockValue(SensorType::VehicleSpeed, 50);
	auto& burnout = engine->module<BurnoutController>().unmock();
	burnout.luaBurnoutRequest = true;
	burnout.update(getTimeNowNt());
	ASSERT_TRUE(burnout.isActive());
	slip(50);
	step(STEP_MS);
	EXPECT_FALSE(atc().activeTcArmed);
	EXPECT_EQ(0, atc().getTimingRetard());
	burnout.luaBurnoutRequest = false;
}

} // namespace
