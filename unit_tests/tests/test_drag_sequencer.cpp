#include "pch.h"

#include "drag_sequencer.h"
#include "gppwm_channel_reader.h"

namespace {

class DragSequencerTest : public ::testing::Test {
protected:
	void SetUp() override {
		engineConfiguration->launchControlEnabled = true;
		engineConfiguration->launchActivationMode = LUA_LAUNCH;
		engineConfiguration->launchRpmThreshold = 0;
		engineConfiguration->launchSpeedThreshold = 30;

		engineConfiguration->dragSequencerEnabled = true;
		engineConfiguration->launchDetectSource = launch_detect_source_e::SwitchRelease;
		engineConfiguration->launchDetectAllowUnstaged = false;
		engineConfiguration->launchDetectDebounceMs = 0;
		engineConfiguration->launchDetectSpeed = 0;
		engineConfiguration->launchConfirmSpeed = 0;
		engineConfiguration->launchConfirmWindowMs = 500;
		engineConfiguration->launchRejectUnconfirmed = false;
		engineConfiguration->runMaxTime = 0;
		engineConfiguration->runEndTps = 0;
		engineConfiguration->runEndOnBrake = false;

		drag().onEngineStop();
		drag().runCounter = 0;
		engine->launchController.luaLaunchState = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		step(0);
	}

	void TearDown() override {
		engine->launchController.luaLaunchState = false;
	}

	static DragSequencer& drag() {
		return engine->module<DragSequencer>().unmock();
	}

	// launch control input (Lua activation mode stands for the button/clutch)
	void setInput(bool held) {
		engine->launchController.luaLaunchState = held;
	}

	void step(int ms) {
		advanceTimeUs(ms * 1000);
		engine->launchController.update();
		drag().update(getTimeNowNt());
	}

	void stage() {
		setInput(true);
		step(10);
		ASSERT_EQ(drag_state_e::Staged, drag().getState());
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(DragSequencerTest, disabledStaysNormal) {
	engineConfiguration->dragSequencerEnabled = false;
	setInput(true);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	setInput(false);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_EQ(0, drag().getTimeSinceLaunch());
}

TEST_F(DragSequencerTest, stagedOnlyWithLaunchControlEnabled) {
	engineConfiguration->launchControlEnabled = false;
	setInput(true);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
}

TEST_F(DragSequencerTest, abortWithoutLaunchWhenNothingIsDetected) {
	engineConfiguration->launchDetectSource = launch_detect_source_e::Lua;
	stage();
	setInput(false);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_EQ(0, drag().runCounter);
}

TEST_F(DragSequencerTest, releaseIsTimeZero) {
	engineConfiguration->launchDetectDebounceMs = 20;
	stage();
	setInput(false);
	step(5);
	// debounce pending: still staged
	EXPECT_EQ(drag_state_e::Staged, drag().getState());
	step(15);
	EXPECT_EQ(drag_state_e::Staged, drag().getState());
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_EQ(static_cast<uint8_t>(launch_detect_source_e::SwitchRelease), drag().launchDetectSourceUsed);
	// t = 0 is the first released sample, 20 ms before the debounce validated it
	EXPECT_NEAR(0.020f, drag().getTimeSinceLaunch(), 1e-4);
	step(100);
	EXPECT_NEAR(0.120f, drag().getTimeSinceLaunch(), 1e-4);
	EXPECT_EQ(1, drag().runCounter);
	EXPECT_TRUE(drag().launchConfirmed);
}

TEST_F(DragSequencerTest, blipShorterThanDebounceKeepsStaged) {
	engineConfiguration->launchDetectDebounceMs = 20;
	stage();
	setInput(false);
	step(5);
	setInput(true);
	step(5);
	EXPECT_EQ(drag_state_e::Staged, drag().getState());
	// the debounce restarts on the next release
	setInput(false);
	step(10);
	step(10);
	EXPECT_EQ(drag_state_e::Staged, drag().getState());
	step(10);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
}

TEST_F(DragSequencerTest, confirmationBySpeed) {
	engineConfiguration->launchConfirmSpeed = 5;
	stage();
	setInput(false);
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_FALSE(drag().launchConfirmed);
	EXPECT_EQ(0, drag().runCounter);

	Sensor::setMockValue(SensorType::VehicleSpeed, 6);
	step(200);
	EXPECT_TRUE(drag().launchConfirmed);
	EXPECT_EQ(1, drag().runCounter);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
}

TEST_F(DragSequencerTest, falseStartWhenNotConfirmedInWindow) {
	engineConfiguration->launchConfirmSpeed = 5;
	stage();
	setInput(false);
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	Sensor::setMockValue(SensorType::VehicleSpeed, 2);
	step(400);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
	step(200);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_TRUE(drag().falseStart);
	EXPECT_EQ(0, drag().runCounter);
	EXPECT_EQ(0, drag().getTimeSinceLaunch());
}

TEST_F(DragSequencerTest, invalidSpeedAcceptsUnconfirmed) {
	engineConfiguration->launchConfirmSpeed = 5;
	stage();
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	setInput(false);
	step(5);
	step(5);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_TRUE(drag().launchUnconfirmed);
	EXPECT_FALSE(drag().launchConfirmed);
	EXPECT_EQ(1, drag().runCounter);
}

TEST_F(DragSequencerTest, invalidSpeedRejectedWhenConfigured) {
	engineConfiguration->launchConfirmSpeed = 5;
	engineConfiguration->launchRejectUnconfirmed = true;
	stage();
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	setInput(false);
	step(5);
	step(5);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_TRUE(drag().falseStart);
	EXPECT_EQ(0, drag().runCounter);
}

TEST_F(DragSequencerTest, runEndsAtMaxTime) {
	engineConfiguration->runMaxTime = 2.5f;
	stage();
	setInput(false);
	step(5);
	step(2400);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
	step(200);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_FALSE(drag().falseStart);
	EXPECT_EQ(1, drag().runCounter);
}

TEST_F(DragSequencerTest, runEndsOnThrottleLift) {
	engineConfiguration->runEndTps = 20;
	engineConfiguration->runEndTpsTimeMs = 300;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 100);
	stage();
	setInput(false);
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());

	// a short lift does not end the run
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	step(200);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 100);
	step(10);
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 10);
	step(10);
	step(200);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
	step(100);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
}

TEST_F(DragSequencerTest, runEndsOnBrake) {
	engineConfiguration->runEndOnBrake = true;
	stage();
	setInput(false);
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	engine->engineState.brakePedalState = true;
	step(5);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	engine->engineState.brakePedalState = false;
}

TEST_F(DragSequencerTest, stuckInputLeavesStagedAboveSpeedThreshold) {
	stage();
	Sensor::setMockValue(SensorType::VehicleSpeed, 40);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_TRUE(drag().stagedInputStuck);
	EXPECT_EQ(0, drag().runCounter);
}

TEST_F(DragSequencerTest, stuckInputSpeedFallback) {
	engineConfiguration->launchDetectSpeed = 8;
	stage();
	Sensor::setMockValue(SensorType::VehicleSpeed, 9);
	step(10);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_EQ(static_cast<uint8_t>(launch_detect_source_e::VehicleSpeed), drag().launchDetectSourceUsed);
}

TEST_F(DragSequencerTest, vehicleSpeedSourceAfterRelease) {
	engineConfiguration->launchDetectSource = launch_detect_source_e::VehicleSpeed;
	engineConfiguration->launchDetectSpeed = 3;
	stage();
	setInput(false);
	step(10);
	// released, still within the staged hold-off
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	Sensor::setMockValue(SensorType::VehicleSpeed, 4);
	step(100);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_EQ(static_cast<uint8_t>(launch_detect_source_e::VehicleSpeed), drag().launchDetectSourceUsed);
}

TEST_F(DragSequencerTest, vehicleSpeedSourceRequiresStaging) {
	engineConfiguration->launchDetectSource = launch_detect_source_e::VehicleSpeed;
	engineConfiguration->launchDetectSpeed = 3;
	Sensor::setMockValue(SensorType::VehicleSpeed, 4);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());

	// staging long ago does not count
	stage();
	setInput(false);
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	step(1500);
	Sensor::setMockValue(SensorType::VehicleSpeed, 4);
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());

	engineConfiguration->launchDetectAllowUnstaged = true;
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	step(10);
	Sensor::setMockValue(SensorType::VehicleSpeed, 4);
	step(10);
	EXPECT_EQ(drag_state_e::Run, drag().getState());
}

TEST_F(DragSequencerTest, luaSource) {
	engineConfiguration->launchDetectSource = launch_detect_source_e::Lua;
	// not staged: ignored
	drag().requestLuaLaunch();
	step(10);
	EXPECT_EQ(drag_state_e::Normal, drag().getState());

	stage();
	drag().requestLuaLaunch();
	step(10);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	EXPECT_EQ(static_cast<uint8_t>(launch_detect_source_e::Lua), drag().launchDetectSourceUsed);
	// the request is one-shot
	EXPECT_FALSE(drag().luaLaunchRequest);
}

TEST_F(DragSequencerTest, engineStopEndsRun) {
	stage();
	setInput(false);
	step(5);
	ASSERT_EQ(drag_state_e::Run, drag().getState());
	drag().onEngineStop();
	EXPECT_EQ(drag_state_e::Normal, drag().getState());
	EXPECT_EQ(0, drag().getTimeSinceLaunch());
	EXPECT_EQ(1, drag().runCounter);
}

TEST_F(DragSequencerTest, timeSinceLaunchGppwmChannel) {
	EXPECT_NEAR(0, readGppwmChannel(GPPWM_TimeSinceLaunch).value_or(-1), 1e-6);
	stage();
	setInput(false);
	step(5);
	step(250);
	EXPECT_NEAR(0.25f, readGppwmChannel(GPPWM_TimeSinceLaunch).value_or(-1), 1e-4);
}

} // namespace
