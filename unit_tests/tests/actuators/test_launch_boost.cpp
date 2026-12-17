// [tag:launch_boost] see BoostController::updateLaunchBoostState()
#include "pch.h"

#include "boost_control.h"
#include "launch_control.h"

namespace {

constexpr int LAUNCH_RPM = 4000;
constexpr float SAFE_DUTY = 12;

BoostController& boost() {
	return engine->module<BoostController>().unmock();
}

void setupLaunchAndBoost() {
	engineConfiguration->launchControlEnabled = true;
	engineConfiguration->launchActivationMode = ALWAYS_ACTIVE_LAUNCH;
	engineConfiguration->launchSpeedThreshold = 10;
	engineConfiguration->launchRpmThreshold = 0;
	engineConfiguration->launchTpsThreshold = 10;
	engineConfiguration->launchRpm = LAUNCH_RPM;
	engineConfiguration->launchRpmWindow = 500;

	engineConfiguration->isBoostControlEnabled = true;
	engineConfiguration->boostType = OPEN_LOOP;
	engineConfiguration->boostControlSafeDutyCycle = SAFE_DUTY;
	engineConfiguration->boostControlMinRpm = 2000;
	engineConfiguration->boostControlMinTps = 30;
	engineConfiguration->boostControlMinMap = 110;
	engineConfiguration->minimumBoostClosedLoopMap = 100;

	engineConfiguration->launchBoostDuty = 65;
	engineConfiguration->launchBoostTarget = 180;

	Sensor::setMockValue(SensorType::DriverThrottleIntent, 80);
	Sensor::setMockValue(SensorType::Tps1, 80);
	Sensor::setMockValue(SensorType::VehicleSpeed, 0);
	Sensor::setMockValue(SensorType::Rpm, LAUNCH_RPM);
	// a turbo against the two-step: below the minimum MAP for boost control
	Sensor::setMockValue(SensorType::Map, 100);
}

void setPid(float p, float i) {
	engineConfiguration->boostPid.pFactor = p;
	engineConfiguration->boostPid.iFactor = i;
	engineConfiguration->boostPid.dFactor = 0;
	engineConfiguration->boostPid.offset = 0;
	engineConfiguration->boostPid.minValue = -20;
	engineConfiguration->boostPid.maxValue = 20;
}

void step() {
	engine->launchController.update();
	boost().onFastCallback();
}

TEST(LaunchBoost, offByDefault) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();

	EXPECT_EQ(launch_boost_mode_e::Off, engineConfiguration->launchBoostMode);
	step();
	ASSERT_TRUE(engine->launchController.isLaunchCondition);
	EXPECT_FALSE(boost().isLaunchBoostActive);
	// legacy: the minimum MAP gate holds the safe duty against the two-step
	EXPECT_FALSE(boost().isBoostControlled);
	EXPECT_NEAR(SAFE_DUTY, boost().boostOutput, 0.01);
}

TEST(LaunchBoost, fixedDutyBypassesMinimumGates) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();
	engineConfiguration->launchBoostMode = launch_boost_mode_e::FixedDuty;
	engineConfiguration->boostType = CLOSED_LOOP;
	setPid(1, 0);

	step();
	EXPECT_TRUE(boost().isLaunchBoostActive);
	EXPECT_TRUE(boost().isBoostControlled);
	// fixed duty holds the closed loop at zero
	EXPECT_EQ(0, boost().boostControllerClosedLoopPart);
	EXPECT_NEAR(65, boost().boostOutput, 0.01);

	// pre-launch window counts too
	Sensor::setMockValue(SensorType::Rpm, LAUNCH_RPM - 300);
	step();
	ASSERT_TRUE(engine->launchController.isPreLaunchCondition);
	EXPECT_NEAR(65, boost().boostOutput, 0.01);
}

TEST(LaunchBoost, targetPressureRunsClosedLoopFromTheFirstKpa) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();
	engineConfiguration->launchBoostMode = launch_boost_mode_e::TargetPressure;
	engineConfiguration->boostType = CLOSED_LOOP;
	setPid(0.1f, 0);
	// MAP below the minimum closed loop MAP: normally no correction
	Sensor::setMockValue(SensorType::Map, 90);

	step();
	EXPECT_TRUE(boost().isLaunchBoostActive);
	EXPECT_NEAR(180, (float)boost().boostControlTarget, 0.1);
	// 0.1 % per kPa x 90 kPa error
	EXPECT_NEAR(9, boost().boostControllerClosedLoopPart, 0.5);
	EXPECT_NEAR(65 + 9, boost().boostOutput, 0.5);
}

TEST(LaunchBoost, invalidMapTurnsLaunchBoostOff) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();
	engineConfiguration->launchBoostMode = launch_boost_mode_e::FixedDuty;
	Sensor::resetMockValue(SensorType::Map);

	step();
	EXPECT_FALSE(boost().isLaunchBoostActive);
	EXPECT_NEAR(SAFE_DUTY, boost().boostOutput, 0.01);
}

TEST(LaunchBoost, pidStartsFromThePreloadWhenLaunchEnds) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();
	engineConfiguration->launchBoostMode = launch_boost_mode_e::TargetPressure;
	engineConfiguration->boostType = CLOSED_LOOP;
	engineConfiguration->launchBoostPreload = 7;
	// integral only, so the closed loop part shows the integral
	setPid(0, 1);

	// wind the integral up during launch: far below the launch target
	for (int i = 0; i < 200; i++) {
		step();
	}
	ASSERT_TRUE(boost().isLaunchBoostActive);
	ASSERT_NEAR(20, boost().boostControllerClosedLoopPart, 0.5);

	// launch: vehicle speed above the launch threshold ends launch control
	Sensor::setMockValue(SensorType::VehicleSpeed, 30);
	Sensor::setMockValue(SensorType::Map, 150);
	engine->launchController.update();
	ASSERT_FALSE(engine->launchController.isLaunchOrPreLaunchCondition());
	boost().updateLaunchBoostState();
	EXPECT_TRUE(boost().launchBoostPreloadPending);

	// the first normal closed loop step starts from the preload, not from +20
	const float target = boost().getSetpoint().value_or(0);
	const float closedLoop = boost().getClosedLoop(target, 150).value_or(-1000);
	EXPECT_FALSE(boost().launchBoostPreloadPending);
	const float integralStep = (target - 150) * FAST_CALLBACK_PERIOD_MS / 1000.0f;
	EXPECT_NEAR(7 + integralStep, closedLoop, 0.6);
}

TEST(LaunchBoost, preloadWaitsForTheClosedLoopThreshold) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	setupLaunchAndBoost();
	engineConfiguration->launchBoostMode = launch_boost_mode_e::FixedDuty;
	engineConfiguration->boostType = CLOSED_LOOP;
	engineConfiguration->launchBoostPreload = -5;
	setPid(0, 1);

	step();
	ASSERT_TRUE(boost().isLaunchBoostActive);
	Sensor::setMockValue(SensorType::VehicleSpeed, 30);
	step();
	ASSERT_FALSE(boost().isLaunchBoostActive);
	// still below the minimum closed loop MAP: the preload stays pending
	EXPECT_EQ(0, boost().getClosedLoop(200, 90).value_or(-1000));
	EXPECT_TRUE(boost().launchBoostPreloadPending);

	EXPECT_NEAR(-5, boost().getClosedLoop(150, 150).value_or(-1000), 0.01);
	EXPECT_FALSE(boost().launchBoostPreloadPending);
}

} // namespace
