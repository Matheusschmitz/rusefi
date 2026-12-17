// [tag:drag_gear] see drag_sequencer.h
#include "pch.h"

#include "drag_sequencer.h"
#include "boost_control.h"
#include "gppwm_channel_reader.h"

namespace {

class DragGearTest : public ::testing::Test {
protected:
	void SetUp() override {
		engineConfiguration->launchControlEnabled = true;
		engineConfiguration->launchActivationMode = LUA_LAUNCH;
		engineConfiguration->launchRpmThreshold = 0;
		engineConfiguration->launchSpeedThreshold = 30;

		engineConfiguration->dragSequencerEnabled = true;
		engineConfiguration->launchDetectSource = launch_detect_source_e::SwitchRelease;
		engineConfiguration->launchDetectDebounceMs = 0;
		engineConfiguration->launchDetectSpeed = 0;
		engineConfiguration->launchConfirmSpeed = 0;
		engineConfiguration->runMaxTime = 0;
		engineConfiguration->runEndTps = 0;
		engineConfiguration->runEndOnBrake = false;

		engineConfiguration->dragGearSource = drag_gear_source_e::Detected;
		engineConfiguration->shiftCountFlatShift = true;
		engineConfiguration->dragGearFallback = 2;
		engineConfiguration->shiftRpmDropPercent = 0;
		engineConfiguration->shiftMinIntervalMs = 200;
		engineConfiguration->gearChangeConfirmTime = 50;
		engineConfiguration->dragGearRpmLimitHyst = 200;
		engineConfiguration->totalGearsCount = 3;

		drag().onEngineStop();
		drag().luaDragGear = 0;
		engine->launchController.luaLaunchState = false;
		engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		Sensor::setMockValue(SensorType::Rpm, 3000);
		step(0);
	}

	static DragSequencer& drag() {
		return engine->module<DragSequencer>().unmock();
	}

	void step(int ms) {
		advanceTimeUs(ms * 1000);
		engine->launchController.update();
		drag().update(getTimeNowNt());
	}

	void startRun() {
		engine->launchController.luaLaunchState = true;
		step(10);
		ASSERT_EQ(drag_state_e::Staged, drag().getState());
		engine->launchController.luaLaunchState = false;
		step(10);
		ASSERT_EQ(drag_state_e::Run, drag().getState());
	}

	void flatShift(bool active) {
		engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = active;
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(DragGearTest, disabledSequencerIsNeutral) {
	engineConfiguration->dragSequencerEnabled = false;
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	engineConfiguration->dragGearTimingAdder[1] = -3;
	drag().luaDragGear = 2;
	step(10);
	EXPECT_EQ(0, drag().getDragGear());
	EXPECT_EQ(0, drag().getGearTimingAdder());
	EXPECT_EQ(0, drag().getGearSparkSkipRatio());
}

TEST_F(DragGearTest, detectedGearNeedsConfirmation) {
	Sensor::setMockValue(SensorType::DetectedGear, 2);
	step(10);
	EXPECT_EQ(0, drag().getDragGear());
	step(30);
	EXPECT_EQ(0, drag().getDragGear());
	step(20);
	EXPECT_EQ(2, drag().getDragGear());

	// a short glitch to another gear is ignored
	Sensor::setMockValue(SensorType::DetectedGear, 3);
	step(20);
	Sensor::setMockValue(SensorType::DetectedGear, 2);
	step(10);
	EXPECT_EQ(2, drag().getDragGear());

	// neutral (0) is confirmed like any gear
	Sensor::setMockValue(SensorType::DetectedGear, 0);
	step(10);
	EXPECT_EQ(2, drag().getDragGear());
	step(50);
	EXPECT_EQ(0, drag().getDragGear());
	EXPECT_FALSE(drag().gearFallbackActive);
}

TEST_F(DragGearTest, shiftCounterOnlyDuringRun) {
	engineConfiguration->dragGearSource = drag_gear_source_e::ShiftCounter;
	flatShift(true);
	step(10);
	flatShift(false);
	step(10);
	EXPECT_EQ(0, drag().getDragGear());

	startRun();
	EXPECT_EQ(1, drag().getDragGear());
	EXPECT_EQ(0, drag().shiftCount);

	// a shift right after the launch is inside the minimum interval
	flatShift(true);
	step(10);
	flatShift(false);
	EXPECT_EQ(1, drag().getDragGear());

	step(300);
	flatShift(true);
	step(10);
	EXPECT_EQ(2, drag().getDragGear());
	// holding the flat shift is one shift
	step(300);
	EXPECT_EQ(2, drag().getDragGear());
	flatShift(false);
	step(10);

	flatShift(true);
	step(10);
	flatShift(false);
	EXPECT_EQ(3, drag().getDragGear());

	// capped at totalGearsCount
	step(300);
	flatShift(true);
	step(10);
	EXPECT_EQ(3, drag().getDragGear());
	EXPECT_EQ(2, drag().shiftCount);
}

TEST_F(DragGearTest, shiftCounterByRpmDrop) {
	engineConfiguration->dragGearSource = drag_gear_source_e::ShiftCounter;
	engineConfiguration->shiftCountFlatShift = false;
	engineConfiguration->shiftRpmDropPercent = 20;
	startRun();
	Sensor::setMockValue(SensorType::Rpm, 7000);
	step(300);
	// 15 % below the peak: not a shift
	Sensor::setMockValue(SensorType::Rpm, 5950);
	step(10);
	EXPECT_EQ(1, drag().getDragGear());
	// 25 % below the peak
	Sensor::setMockValue(SensorType::Rpm, 5250);
	step(10);
	EXPECT_EQ(2, drag().getDragGear());
	// the peak restarts at the shift: climbing again is not another shift
	Sensor::setMockValue(SensorType::Rpm, 7000);
	step(300);
	EXPECT_EQ(2, drag().getDragGear());
	// the flat shift input is not counted when shiftCountFlatShift is off
	flatShift(true);
	step(10);
	EXPECT_EQ(2, drag().getDragGear());
}

TEST_F(DragGearTest, fallbackGearDuringRun) {
	// detected gear unknown (neutral) during a run
	Sensor::setMockValue(SensorType::DetectedGear, 0);
	startRun();
	EXPECT_EQ(2, drag().getDragGear());
	EXPECT_TRUE(drag().gearFallbackActive);

	Sensor::setMockValue(SensorType::DetectedGear, 1);
	step(10);
	EXPECT_TRUE(drag().gearFallbackActive);
	step(50);
	EXPECT_EQ(1, drag().getDragGear());
	EXPECT_FALSE(drag().gearFallbackActive);
}

TEST_F(DragGearTest, luaSourceAndReset) {
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	drag().luaDragGear = 4;
	step(10);
	EXPECT_EQ(4, drag().getDragGear());
	engine->resetLua();
	step(10);
	EXPECT_EQ(0, drag().getDragGear());
}

TEST_F(DragGearTest, gearRpmLimitCutsThroughTheArbiter) {
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	engineConfiguration->dragGearRpmLimit[1] = 6000;
	drag().luaDragGear = 2;

	Sensor::setMockValue(SensorType::Rpm, 5900);
	step(10);
	EXPECT_FALSE(drag().gearRpmLimitActive);

	Sensor::setMockValue(SensorType::Rpm, 6000);
	step(10);
	EXPECT_TRUE(drag().gearRpmLimitActive);
	EXPECT_EQ(1, drag().getGearSparkSkipRatio());
	engine->engineState.updateSparkSkip();
	EXPECT_EQ(1, engine->hardSparkLimiter.getTargetSkipRatio());
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Gear), engine->engineState.torqueReductionSparkCutOwner);

	// hysteresis
	Sensor::setMockValue(SensorType::Rpm, 5850);
	step(10);
	EXPECT_TRUE(drag().gearRpmLimitActive);
	Sensor::setMockValue(SensorType::Rpm, 5790);
	step(10);
	EXPECT_FALSE(drag().gearRpmLimitActive);

	// no limit configured for another gear
	Sensor::setMockValue(SensorType::Rpm, 7000);
	drag().luaDragGear = 3;
	step(10);
	EXPECT_FALSE(drag().gearRpmLimitActive);
}

TEST_F(DragGearTest, timingAdder) {
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	engineConfiguration->dragGearTimingAdder[0] = -4;
	EXPECT_NEAR(20, getRunningAdvance(3000, 50), EPS4D);

	drag().luaDragGear = 1;
	step(10);
	EXPECT_NEAR(16, getRunningAdvance(3000, 50), EPS4D);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Gear), engine->engineState.torqueReductionTimingOwner);
}

TEST_F(DragGearTest, boostTargetAdder) {
	engineConfiguration->isBoostControlEnabled = true;
	engineConfiguration->boostType = CLOSED_LOOP;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 80);
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	engineConfiguration->dragGearBoostTargetAdder[2] = 15;
	auto& boost = engine->module<BoostController>().unmock();

	const float base = boost.getSetpoint().value_or(-1000);
	drag().luaDragGear = 3;
	step(10);
	EXPECT_NEAR(15, drag().getGearBoostTargetAdder(), EPS4D);
	EXPECT_NEAR(base + 15, boost.getSetpoint().value_or(-1000), EPS4D);
}

TEST_F(DragGearTest, gppwmChannel) {
	engineConfiguration->dragGearSource = drag_gear_source_e::Lua;
	drag().luaDragGear = 3;
	step(10);
	EXPECT_NEAR(3, readGppwmChannel(GPPWM_DragGear).value_or(-1), 1e-6);
}

} // namespace
