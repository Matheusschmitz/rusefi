// [tag:burnout_mode] see burnout.h
#include "pch.h"

#include "burnout.h"
#include "drag_sequencer.h"

namespace {

BurnoutController& burnout() {
	return engine->module<BurnoutController>().unmock();
}

void setupBurnout() {
	engineConfiguration->burnoutEnabled = true;
	engineConfiguration->burnoutActivationMode = burnout_activation_e::Lua;
	engineConfiguration->burnoutRpm = 4000;
	engineConfiguration->burnoutRpmHysteresis = 200;
	engineConfiguration->burnoutMaxSpeed = 40;
	engineConfiguration->burnoutMinClt = 60;
	engineConfiguration->burnoutMaxTime = 0;
	engineConfiguration->burnoutMaxEgt = 0;
	Sensor::setMockValue(SensorType::Clt, 85);
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	Sensor::setMockValue(SensorType::Rpm, 3000);
	burnout().luaBurnoutRequest = true;
}

void step() {
	burnout().update(getTimeNowNt());
}

float ratioAt(float rpm) {
	Sensor::setMockValue(SensorType::Rpm, rpm);
	step();
	return burnout().getSparkSkipRatio();
}

TEST(Burnout, offByDefault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_FALSE(engineConfiguration->burnoutEnabled);
	setupBurnout();
	engineConfiguration->burnoutEnabled = false;
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_EQ(0, burnout().getSparkSkipRatio());
	EXPECT_EQ(1, burnout().getFuelCoefficient());
}

TEST(Burnout, limitsRpmWithHysteresis) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();

	EXPECT_EQ(0, ratioAt(3000));
	EXPECT_TRUE(burnout().isActive());
	EXPECT_EQ(1, ratioAt(4000));
	EXPECT_EQ(1, ratioAt(3850));
	EXPECT_EQ(1, ratioAt(3800));
	EXPECT_EQ(0, ratioAt(3799));
	EXPECT_EQ(0, ratioAt(3950));
	EXPECT_EQ(1, ratioAt(4001));

	// the arbiter cuts through the hard limiter with Burnout as the owner
	engine->engineState.updateSparkSkip();
	EXPECT_EQ(1, engine->hardSparkLimiter.getTargetSkipRatio());
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Burnout), engine->engineState.torqueReductionSparkCutOwner);

	// releasing the input ends burnout and the cut
	burnout().luaBurnoutRequest = false;
	EXPECT_EQ(0, ratioAt(4500));
	EXPECT_FALSE(burnout().isActive());
}

TEST(Burnout, refusedWithoutWarmEngineOrValidSpeed) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();

	Sensor::setMockValue(SensorType::Clt, 40);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutCltTooLow);

	Sensor::resetMockValue(SensorType::Clt);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutCltTooLow);

	Sensor::setMockValue(SensorType::Clt, 85);
	Sensor::resetMockValue(SensorType::VehicleSpeed);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutSpeedBlocked);

	engineConfiguration->burnoutAllowWithoutVss = true;
	step();
	EXPECT_TRUE(burnout().isActive());
}

TEST(Burnout, inputHeldWhileDrivingIsStuckNotBurnout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	Sensor::setMockValue(SensorType::VehicleSpeed, 80);

	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutInputStuck);
}

TEST(Burnout, speedLimitEndsBurnoutUntilInputIsReleased) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	step();
	ASSERT_TRUE(burnout().isActive());

	Sensor::setMockValue(SensorType::VehicleSpeed, 45);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutNeedsRelease);

	// back to a standstill with the input still held: no re-entry
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	step();
	EXPECT_FALSE(burnout().isActive());

	burnout().luaBurnoutRequest = false;
	step();
	EXPECT_FALSE(burnout().burnoutNeedsRelease);
	burnout().luaBurnoutRequest = true;
	step();
	EXPECT_TRUE(burnout().isActive());
}

TEST(Burnout, maxTimeEndsBurnout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	engineConfiguration->burnoutMaxTime = 2;

	step();
	ASSERT_TRUE(burnout().isActive());
	eth.moveTimeForwardSec(1);
	step();
	EXPECT_TRUE(burnout().isActive());
	EXPECT_NEAR(1, burnout().burnoutTime, 0.01);

	eth.moveTimeForwardSec(1);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutTimedOut);
	EXPECT_TRUE(burnout().burnoutNeedsRelease);
}

TEST(Burnout, egtLimitEndsBurnout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	engineConfiguration->burnoutMaxEgt = 900;
	Sensor::setMockValue(SensorType::EGT1, 700);

	step();
	ASSERT_TRUE(burnout().isActive());

	Sensor::setMockValue(SensorType::EGT1, 910);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutEgtFault);

	// invalid EGT with a limit configured also ends or refuses burnout
	burnout().luaBurnoutRequest = false;
	step();
	burnout().luaBurnoutRequest = true;
	Sensor::resetMockValue(SensorType::EGT1);
	step();
	EXPECT_FALSE(burnout().isActive());
	EXPECT_TRUE(burnout().burnoutEgtFault);
}

TEST(Burnout, timingFuelAndTractionWhileActive) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setWholeTimingTable(20);
	initIgnitionAdvanceControl();
	setupBurnout();
	engineConfiguration->burnoutTimingEnabled = true;
	engineConfiguration->burnoutTiming = 5;
	engineConfiguration->burnoutFuelAdderPercent = 10;
	// traction control would pull 4 degrees and cut half the sparks at this slip
	Sensor::setMockValue(SensorType::WheelSlipRatio, 1.0);
	setTable(engineConfiguration->tractionControlTimingDrop, -4);
	setTable(engineConfiguration->tractionControlIgnitionSkip, 50);

	step();
	ASSERT_TRUE(burnout().isActive());
	EXPECT_NEAR(5, getRunningAdvance(3000, 50), EPS4D);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Burnout), engine->engineState.torqueReductionTimingOwner);
	EXPECT_EQ(0, engine->ignitionState.tractionAdvanceDrop);
	EXPECT_EQ(0, engine->engineState.tractionControlSparkSkip);
	EXPECT_NEAR(1.1f, burnout().getFuelCoefficient(), EPS4D);

	// after burnout, traction control and the timing table are back
	burnout().luaBurnoutRequest = false;
	step();
	EXPECT_NEAR(16, getRunningAdvance(3000, 50), EPS4D);
	EXPECT_NEAR(0.5f, engine->engineState.tractionControlSparkSkip, EPS4D);
}

TEST(Burnout, dragSequencerShowsBurnout) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	engineConfiguration->dragSequencerEnabled = true;
	auto& sequencer = engine->module<DragSequencer>().unmock();

	step();
	sequencer.update(getTimeNowNt());
	EXPECT_EQ(drag_state_e::Burnout, sequencer.getState());

	burnout().luaBurnoutRequest = false;
	step();
	sequencer.update(getTimeNowNt());
	EXPECT_EQ(drag_state_e::Normal, sequencer.getState());
}

TEST(Burnout, luaReloadClearsTheRequest) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupBurnout();
	engine->resetLua();
	EXPECT_FALSE(burnout().luaBurnoutRequest);
}

} // namespace
