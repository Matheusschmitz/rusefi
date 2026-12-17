// [tag:launch_cut_modes] see LaunchControlBase::calculateSparkSkipRatio()
#include "pch.h"

#include "launch_control.h"
#include "spark_logic.h"

namespace {

constexpr int LAUNCH_RPM = 4000;

void setupLaunch() {
	engineConfiguration->launchControlEnabled = true;
	engineConfiguration->launchActivationMode = ALWAYS_ACTIVE_LAUNCH;
	engineConfiguration->launchSpeedThreshold = 0;
	engineConfiguration->launchRpmThreshold = 0;
	engineConfiguration->launchTpsThreshold = 10;
	engineConfiguration->launchRpm = LAUNCH_RPM;
	engineConfiguration->launchRpmWindow = 1000;
	engineConfiguration->launchCorrectionsEndRpm = 0;
	engineConfiguration->initialIgnitionCutPercent = 0;
	engineConfiguration->finalIgnitionCutPercentBeforeLaunch = 0;
	engineConfiguration->launchSparkCutEnable = true;
	engineConfiguration->launchFuelCutEnable = false;
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 50);
}

float ratioAt(float rpm) {
	Sensor::setMockValue(SensorType::Rpm, rpm);
	engine->launchController.update();
	return engine->launchController.getSparkSkipRatio();
}

void setupProportional() {
	engineConfiguration->launchCutMode = launch_cut_mode_e::Proportional;
	engineConfiguration->launchCutFullAbove = 600;
	copyArray(engineConfiguration->launchCutCurveBins, { 0, 100, 200, 300, 400, 500 });
	copyArray(engineConfiguration->launchCutCurve, { 20, 40, 60, 80, 90, 100 });
}

TEST(LaunchCutModes, defaultsKeepLegacyFullCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();

	EXPECT_EQ(launch_cut_mode_e::FullCut, engineConfiguration->launchCutMode);
	EXPECT_EQ(spark_cut_distribution_e::Random, engineConfiguration->launchCutDistribution);
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM));
	EXPECT_EQ(LAUNCH_RPM, engine->launchController.sparkCutThresholdRpm);
	EXPECT_FALSE(engine->launchController.isLaunchSparkRpmRetardCondition());
	ratioAt(LAUNCH_RPM + 1);
	EXPECT_TRUE(engine->launchController.isLaunchSparkRpmRetardCondition());
}

TEST(LaunchCutModes, proportionalFollowsCurveAboveLaunchRpm) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	setupProportional();

	EXPECT_NEAR(0.2f, ratioAt(LAUNCH_RPM), 1e-4);
	EXPECT_NEAR(0.5f, ratioAt(LAUNCH_RPM + 150), 1e-4);
	EXPECT_NEAR(1.0f, ratioAt(LAUNCH_RPM + 550), 1e-4);
	// below launch RPM the pre-launch ramp applies, here configured to zero
	EXPECT_EQ(0, ratioAt(LAUNCH_RPM - 100));
}

TEST(LaunchCutModes, partialModesMoveTheFullCutToTheCeiling) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	setupProportional();

	ratioAt(LAUNCH_RPM + 300);
	EXPECT_EQ(LAUNCH_RPM + 600, engine->launchController.sparkCutThresholdRpm);
	EXPECT_FALSE(engine->launchController.isLaunchSparkRpmRetardCondition());

	ratioAt(LAUNCH_RPM + 601);
	EXPECT_TRUE(engine->launchController.isLaunchSparkRpmRetardCondition());
}

TEST(LaunchCutModes, fixedHysteresisHoldsTheCutUntilRpmDrops) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	engineConfiguration->launchCutMode = launch_cut_mode_e::Hysteresis;
	engineConfiguration->launchCutFullAbove = 500;
	engineConfiguration->launchCutHysteresisMin = 200;
	engineConfiguration->launchCutHysteresisMax = 200;

	EXPECT_EQ(0, ratioAt(LAUNCH_RPM - 50));
	EXPECT_FALSE(engine->launchController.launchCutHoldActive);

	EXPECT_EQ(1, ratioAt(LAUNCH_RPM));
	EXPECT_TRUE(engine->launchController.launchCutHoldActive);
	EXPECT_EQ(200, engine->launchController.launchCutHysteresis);
	// the hard limiter does the cut; the LimpManager full cut stays at the ceiling
	EXPECT_FALSE(engine->launchController.isLaunchSparkRpmRetardCondition());

	// still held while falling through the hysteresis band
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM - 100));
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM - 200));

	// released below launch RPM minus the hysteresis
	EXPECT_EQ(0, ratioAt(LAUNCH_RPM - 201));
	EXPECT_FALSE(engine->launchController.launchCutHoldActive);

	// rising again: no cut until launch RPM
	EXPECT_EQ(0, ratioAt(LAUNCH_RPM - 100));
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM));
}

TEST(LaunchCutModes, randomHysteresisIsDrawnPerCutWithinLimits) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	engineConfiguration->launchCutMode = launch_cut_mode_e::Hysteresis;
	engineConfiguration->launchCutFullAbove = 500;
	engineConfiguration->launchCutHysteresisMin = 100;
	engineConfiguration->launchCutHysteresisMax = 400;

	float smallest = 1e6;
	float largest = 0;
	for (int i = 0; i < 200; i++) {
		ASSERT_EQ(1, ratioAt(LAUNCH_RPM + 10));
		const float hysteresis = engine->launchController.launchCutHysteresis;
		ASSERT_GE(hysteresis, 100);
		ASSERT_LE(hysteresis, 400);
		smallest = std::min(smallest, hysteresis);
		largest = std::max(largest, hysteresis);
		// fall below the largest possible band to release every cut
		ASSERT_EQ(0, ratioAt(LAUNCH_RPM - 450));
	}
	// the draw actually varies from cut to cut
	EXPECT_LT(smallest, 175);
	EXPECT_GT(largest, 325);
}

TEST(LaunchCutModes, hysteresisReleasesWhenLaunchIsNoLongerActive) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	engineConfiguration->launchCutMode = launch_cut_mode_e::Hysteresis;
	engineConfiguration->launchCutFullAbove = 500;
	engineConfiguration->launchCutHysteresisMin = 300;
	engineConfiguration->launchCutHysteresisMax = 300;

	EXPECT_EQ(1, ratioAt(LAUNCH_RPM));
	// driver lifts: TPS below the launch threshold ends launch and the held cut with it
	Sensor::setMockValue(SensorType::DriverThrottleIntent, 0);
	EXPECT_EQ(0, ratioAt(LAUNCH_RPM - 100));
	EXPECT_FALSE(engine->launchController.launchCutHoldActive);
}

TEST(LaunchCutModes, invalidSettingsFallBackToFullCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	setupProportional();

	// zero ceiling
	engineConfiguration->launchCutFullAbove = 0;
	EXPECT_NE(nullptr, getLaunchCutModeError());
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM + 150));
	EXPECT_TRUE(engine->launchController.launchCutConfigInvalid);
	EXPECT_EQ(LAUNCH_RPM, engine->launchController.sparkCutThresholdRpm);
	engineConfiguration->launchCutFullAbove = 600;
	EXPECT_EQ(nullptr, getLaunchCutModeError());

	// curve RPM not increasing
	engineConfiguration->launchCutCurveBins[3] = engineConfiguration->launchCutCurveBins[2];
	EXPECT_NE(nullptr, getLaunchCutModeError());
	EXPECT_EQ(1, ratioAt(LAUNCH_RPM + 150));
	setupProportional();

	// hysteresis min above max
	engineConfiguration->launchCutMode = launch_cut_mode_e::Hysteresis;
	engineConfiguration->launchCutHysteresisMin = 300;
	engineConfiguration->launchCutHysteresisMax = 100;
	EXPECT_NE(nullptr, getLaunchCutModeError());
	EXPECT_EQ(launch_cut_mode_e::FullCut, engine->launchController.getEffectiveCutMode());
}

TEST(LaunchCutModes, invalidSettingsRaiseAndClearConfigError) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	resetConfigErrorStateForUnitTest();
	setupLaunch();
	setupProportional();

	engineConfiguration->launchCutFullAbove = 0;
	refreshConfigErrorState();
	EXPECT_TRUE(hasConfigError());
	EXPECT_STREQ("Launch Cut Mode: Full Cut Above must not be zero - using Full cut", getConfigErrorMessage());

	engineConfiguration->launchCutFullAbove = 600;
	engineConfiguration->launchCutDistribution = spark_cut_distribution_e::Pattern;
	engineConfiguration->launchCutPatternSkip = 2;
	engineConfiguration->launchCutPatternKeep = 0;
	refreshConfigErrorState();
	EXPECT_TRUE(hasConfigError());
	EXPECT_STREQ("Launch Cut Distribution: Pattern Skip and Pattern Keep must not be zero - using Random",
		getConfigErrorMessage());
	EXPECT_EQ(spark_cut_distribution_e::Random, getLaunchCutDistribution().mode);

	engineConfiguration->launchCutPatternKeep = 1;
	refreshConfigErrorState();
	EXPECT_FALSE(hasConfigError());

	// disabled launch spark cut does not complain about unused settings
	engineConfiguration->launchCutFullAbove = 0;
	engineConfiguration->launchSparkCutEnable = false;
	refreshConfigErrorState();
	EXPECT_FALSE(hasConfigError());
	resetConfigErrorStateForUnitTest();
}

TEST(LaunchCutModes, distributionAppliesOnlyWhileLaunchOwnsTheCut) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	setupProportional();
	engineConfiguration->launchCutDistribution = spark_cut_distribution_e::Pattern;
	engineConfiguration->launchCutPatternSkip = 1;
	engineConfiguration->launchCutPatternKeep = 2;

	ratioAt(LAUNCH_RPM + 150);
	engine->engineState.updateSparkSkip();
	EXPECT_EQ(spark_cut_distribution_e::Pattern, engine->hardSparkLimiter.getDistribution().mode);
	EXPECT_EQ(2, engine->hardSparkLimiter.getDistribution().patternKeep);

	// launch over: back to the legacy random draw for every other owner
	ratioAt(1000);
	engine->engineState.updateSparkSkip();
	EXPECT_EQ(spark_cut_distribution_e::Random, engine->hardSparkLimiter.getDistribution().mode);
}

} // namespace

namespace {

TEST(LaunchTimingJitter, zeroByDefaultAndOutsideLaunch) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();

	ratioAt(LAUNCH_RPM + 10);
	EXPECT_EQ(0, engineConfiguration->launchTimingJitter);
	EXPECT_EQ(0, engine->launchController.getTimingJitter());

	engineConfiguration->launchTimingJitter = 5;
	ratioAt(LAUNCH_RPM - 100);
	EXPECT_EQ(0, engine->launchController.getTimingJitter());
}

TEST(LaunchTimingJitter, staysWithinLimitsAndVaries) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	engineConfiguration->launchTimingJitter = 5;
	ratioAt(LAUNCH_RPM + 10);

	float smallest = 100;
	float largest = -100;
	for (int i = 0; i < 500; i++) {
		const float jitter = engine->launchController.getTimingJitter();
		ASSERT_GE(jitter, -5);
		ASSERT_LE(jitter, 5);
		smallest = std::min(smallest, jitter);
		largest = std::max(largest, jitter);
	}
	EXPECT_LT(smallest, -4);
	EXPECT_GT(largest, 4);
}

TEST(LaunchTimingJitter, appliesWhileHysteresisHoldsBelowLaunchRpm) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	engineConfiguration->launchCutMode = launch_cut_mode_e::Hysteresis;
	engineConfiguration->launchCutFullAbove = 500;
	engineConfiguration->launchCutHysteresisMin = 300;
	engineConfiguration->launchCutHysteresisMax = 300;
	engineConfiguration->launchTimingJitter = 5;

	ratioAt(LAUNCH_RPM);
	ratioAt(LAUNCH_RPM - 100);
	ASSERT_TRUE(engine->launchController.launchCutHoldActive);
	bool sawOffset = false;
	for (int i = 0; i < 20; i++) {
		sawOffset |= engine->launchController.getTimingJitter() != 0;
	}
	EXPECT_TRUE(sawOffset);
}

TEST(LaunchTimingJitter, offsetsThePreparedSparkTiming) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunch();
	ratioAt(LAUNCH_RPM + 10);

	const float base = engine->engineState.timingAdvance[getCylinderNumberAtIndex(0)];
	engineConfiguration->launchTimingJitter = 5;
	float smallest = 100;
	float largest = -100;
	for (int i = 0; i < 50; i++) {
		initializeIgnitionActions();
		const float prepared = engine->outputChannels.ignitionAdvanceCyl[0];
		smallest = std::min(smallest, prepared);
		largest = std::max(largest, prepared);
	}
	EXPECT_GE(smallest, base - 5 - 1e-3);
	EXPECT_LE(largest, base + 5 + 1e-3);
	EXPECT_GT(largest - smallest, 2);
}

} // namespace

namespace {

TEST(LaunchCutModes, rollingLaunchCanOptIntoTheLaunchDistribution) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->launchCutDistribution = spark_cut_distribution_e::Distributed;
	engineConfiguration->launchCutMaxConsecutive = 3;
	engine->module<RollingLaunchControl>().unmock().rollingLaunchSparkSkipRatio = 0.5f;

	engine->engineState.updateSparkSkip();
	ASSERT_EQ(static_cast<uint8_t>(TorqueReductionOwner::RollingLaunch),
		engine->engineState.torqueReductionSparkCutOwner);
	EXPECT_EQ(spark_cut_distribution_e::Random, engine->hardSparkLimiter.getDistribution().mode);

	engineConfiguration->rollingLaunchUseLaunchCutDistribution = true;
	engine->engineState.updateSparkSkip();
	EXPECT_EQ(spark_cut_distribution_e::Distributed, engine->hardSparkLimiter.getDistribution().mode);
	EXPECT_EQ(3, engine->hardSparkLimiter.getDistribution().maxConsecutive);
}

} // namespace
