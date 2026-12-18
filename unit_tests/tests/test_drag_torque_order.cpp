// [tag:drag_tc_order] order of the drag torque modules relative to the ignition calculation
#include "pch.h"

#include "drag_sequencer.h"
#include "passive_tc.h"

namespace {

class DragTorqueOrderTest : public ::testing::Test {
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
		setTable(engineConfiguration->passiveTcTimingTable, -6);
		setTable(engineConfiguration->passiveTcCutTable, 30);

		engine->module<DragSequencer>().unmock().luaDragGear = 1;
		engine->launchController.luaLaunchState = false;
		Sensor::setMockValue(SensorType::VehicleSpeed, 0);
		Sensor::setMockValue(SensorType::Rpm, 3000);
	}

	// one 200 Hz fast callback, as the ECU runs it
	static void tick() {
		advanceTimeUs(5000);
		engine->periodicFastCallback();
	}

	static drag_state_e state() {
		return engine->module<DragSequencer>().unmock().getState();
	}

	static uint8_t cutOwner() {
		return engine->engineState.torqueReductionSparkCutOwner;
	}

	static uint8_t timingOwner() {
		return engine->engineState.torqueReductionTimingOwner;
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

// The launch tick: the sequencer enters RUN and the passive tables ask for 6 degrees
// less timing and a 30 % spark cut. The ignition calculation of that same tick does
// not see the requests yet.
TEST_F(DragTorqueOrderTest, launchTickTimingWaitsOneTick) {
	engine->launchController.luaLaunchState = true;
	tick();
	tick();
	ASSERT_EQ(drag_state_e::Staged, state());

	engine->launchController.luaLaunchState = false;
	tick();
	ASSERT_EQ(drag_state_e::Run, state());
	EXPECT_NEAR(-6, engine->module<PassiveTractionControl>().unmock().getTimingAdder(), 1e-3);
	// current behavior: the launch tick has no passive retard and no passive cut
	EXPECT_EQ((uint8_t)TorqueReductionOwner::None, timingOwner());
	EXPECT_EQ((uint8_t)TorqueReductionOwner::None, cutOwner());

	tick();
	EXPECT_EQ((uint8_t)TorqueReductionOwner::PassiveTraction, timingOwner());
	EXPECT_EQ((uint8_t)TorqueReductionOwner::PassiveTraction, cutOwner());
}

} // namespace
