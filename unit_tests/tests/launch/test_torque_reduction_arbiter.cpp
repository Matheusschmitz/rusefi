#include "pch.h"

#include "torque_reduction_arbiter.h"

namespace {

// Spark limiter targets as computed by SoftSparkLimiter::updateTargetSkipRatio() before the
// arbiter existed. The arbiter must reproduce them exactly.
float legacySoftTarget(const SparkCutRequests& r, bool useHardSkipInTraction) {
	return r.luaSoft + (useHardSkipInTraction ? 0 : r.traction);
}

float legacyHardTarget(const SparkCutRequests& r, bool useHardSkipInTraction) {
	return r.luaHard + (useHardSkipInTraction ? r.traction : 0)
		+ (r.launch + r.shiftTorqueReduction + r.rollingLaunch);
}

TEST(TorqueReductionArbiter, legacyEquivalence) {
	const float values[] = { 0, 0.05f, 0.3f, 1, 2.5f };
	int combinations = 0;
	for (bool useHardSkipInTraction : { false, true }) {
		for (float luaSoft : values)
		for (float luaHard : values)
		for (float traction : values)
		for (float launch : values)
		for (float shift : values)
		for (float rolling : values) {
			SparkCutRequests r;
			r.luaSoft = luaSoft;
			r.luaHard = luaHard;
			r.traction = traction;
			r.launch = launch;
			r.shiftTorqueReduction = shift;
			r.rollingLaunch = rolling;

			auto decision = arbitrateSparkCut(r, useHardSkipInTraction);
			ASSERT_EQ(legacySoftTarget(r, useHardSkipInTraction), decision.softRatio);
			ASSERT_EQ(legacyHardTarget(r, useHardSkipInTraction), decision.hardRatio);
			combinations++;
		}
	}
	EXPECT_EQ(2 * 5 * 5 * 5 * 5 * 5 * 5, combinations);
}

// [tag:drag_traction_max] one tyre spin: the strongest drag traction request wins
TEST(TorqueReductionArbiter, dragTractionRequestsTakeTheLargest) {
	SparkCutRequests r;
	r.engineAccel = 0.1f;
	r.passiveTraction = 0.3f;
	r.activeTraction = 0.2f;
	auto decision = arbitrateSparkCut(r, false);
	EXPECT_FLOAT_EQ(0.3f, decision.softRatio);
	EXPECT_EQ(0, decision.hardRatio);
	EXPECT_EQ(TorqueReductionOwner::PassiveTraction, decision.owner);

	r.activeTraction = 0.45f;
	decision = arbitrateSparkCut(r, true);
	EXPECT_EQ(0, decision.softRatio);
	EXPECT_FLOAT_EQ(0.45f, decision.hardRatio);
	EXPECT_EQ(TorqueReductionOwner::ActiveTraction, decision.owner);

	// the legacy slip table request still adds, and so do launch and Lua
	r.traction = 0.1f;
	r.launch = 0.2f;
	r.luaHard = 0.05f;
	decision = arbitrateSparkCut(r, true);
	EXPECT_FLOAT_EQ(0.45f + 0.1f + 0.2f + 0.05f, decision.hardRatio);
}

TEST(TorqueReductionArbiter, noRequestsNoOwner) {
	auto decision = arbitrateSparkCut({}, false);
	EXPECT_EQ(0, decision.softRatio);
	EXPECT_EQ(0, decision.hardRatio);
	EXPECT_EQ(TorqueReductionOwner::None, decision.owner);
}

TEST(TorqueReductionArbiter, ownerIsLargestContribution) {
	SparkCutRequests r;
	r.traction = 0.2f;
	r.launch = 0.1f;
	EXPECT_EQ(TorqueReductionOwner::Traction, arbitrateSparkCut(r, false).owner);

	r.shiftTorqueReduction = 0.5f;
	EXPECT_EQ(TorqueReductionOwner::ShiftTorqueReduction, arbitrateSparkCut(r, false).owner);

	r.rollingLaunch = 0.6f;
	EXPECT_EQ(TorqueReductionOwner::RollingLaunch, arbitrateSparkCut(r, true).owner);

	// Lua soft and hard requests count together
	r.luaSoft = 0.4f;
	r.luaHard = 0.4f;
	EXPECT_EQ(TorqueReductionOwner::Lua, arbitrateSparkCut(r, false).owner);
}

TEST(TorqueReductionArbiter, tieGoesToArmedFunction) {
	SparkCutRequests r;
	r.luaHard = 1;
	r.traction = 1;
	r.launch = 1;
	EXPECT_EQ(TorqueReductionOwner::Launch, arbitrateSparkCut(r, false).owner);
}

TEST(TorqueReductionArbiter, engineAppliesDecisionAndPublishesLogChannels) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->useHardSkipInTraction = false;

	engine->engineState.luaSoftSparkSkip = 0.1f;
	engine->engineState.luaHardSparkSkip = 0.2f;
	engine->engineState.tractionControlSparkSkip = 0.3f;
	engine->engineState.updateSparkSkip();

	EXPECT_NEAR(0.4f, engine->softSparkLimiter.getTargetSkipRatio(), EPS4D);
	EXPECT_NEAR(0.2f, engine->hardSparkLimiter.getTargetSkipRatio(), EPS4D);
	EXPECT_NEAR(40, engine->engineState.torqueReductionSoftSparkCut, EPS4D);
	EXPECT_NEAR(20, engine->engineState.torqueReductionHardSparkCut, EPS4D);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Traction), engine->engineState.torqueReductionSparkCutOwner);
}

TEST(TorqueReductionArbiter, timingOverrideWinsOverRetard) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	TorqueReductionArbiter arbiter;

	arbiter.startTimingUpdate();
	EXPECT_EQ(TorqueReductionOwner::None, arbiter.getTimingOwner());

	arbiter.reportTimingRetard(TorqueReductionOwner::Traction, 5);
	arbiter.reportTimingRetard(TorqueReductionOwner::RollingLaunch, 3);
	EXPECT_EQ(TorqueReductionOwner::Traction, arbiter.getTimingOwner());

	arbiter.reportTimingRetard(TorqueReductionOwner::RollingLaunch, 8);
	EXPECT_EQ(TorqueReductionOwner::RollingLaunch, arbiter.getTimingOwner());

	// advance added by a function is not a reduction
	arbiter.reportTimingRetard(TorqueReductionOwner::Traction, -20);
	EXPECT_EQ(TorqueReductionOwner::RollingLaunch, arbiter.getTimingOwner());

	arbiter.reportTimingOverride(TorqueReductionOwner::Launch);
	EXPECT_EQ(TorqueReductionOwner::Launch, arbiter.getTimingOwner());
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Launch), engine->engineState.torqueReductionTimingOwner);

	arbiter.startTimingUpdate();
	EXPECT_EQ(TorqueReductionOwner::None, arbiter.getTimingOwner());
}

TEST(TorqueReductionArbiter, timingOwnerFromAdvanceCalculation) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setWholeTimingTable(10);
	initIgnitionAdvanceControl();
	Sensor::setMockValue(SensorType::Clt, 35);
	Sensor::setMockValue(SensorType::VehicleSpeed, 10.0);
	Sensor::setMockValue(SensorType::WheelSlipRatio, 1.0);

	setTable(engineConfiguration->tractionControlTimingDrop, 0);
	getRunningAdvance(4500, 50);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::None), engine->engineState.torqueReductionTimingOwner);

	setTable(engineConfiguration->tractionControlTimingDrop, -4);
	EXPECT_NEAR(6, getRunningAdvance(4500, 50), EPS4D);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::Traction), engine->engineState.torqueReductionTimingOwner);

	// shift torque reduction replaces the running advance
	engineConfiguration->torqueReductionEnabled = true;
	engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = true;
	getRunningAdvance(4500, 50);
	EXPECT_EQ(static_cast<uint8_t>(TorqueReductionOwner::ShiftTorqueReduction), engine->engineState.torqueReductionTimingOwner);
	engine->shiftTorqueReductionController.isFlatShiftConditionSatisfied = false;
}

} // namespace
