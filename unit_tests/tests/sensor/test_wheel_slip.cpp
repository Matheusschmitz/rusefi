#include "pch.h"
#include "init.h"

namespace {

class WheelSlipFromAuxSpeed : public ::testing::Test {
protected:
	void SetUp() override {
		engineConfiguration->useAuxSpeedForSlipRatio = true;
		engineConfiguration->useVssAsSecondWheelSpeed = true;
		engineConfiguration->auxSpeed1Multiplier = 1;
		deinitAuxSpeedSensors();
		initAuxSpeedSensors();
	}

	void TearDown() override {
		deinitAuxSpeedSensors();
	}

	SensorResult slipFor(float auxSpeed1, float vehicleSpeed) {
		Sensor::setMockValue(SensorType::AuxSpeed1, auxSpeed1);
		Sensor::setMockValue(SensorType::VehicleSpeed, vehicleSpeed);
		return Sensor::get(SensorType::WheelSlipRatio);
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(WheelSlipFromAuxSpeed, ratioOfValidSpeeds) {
	auto slip = slipFor(110, 100);
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1.1f, slip.Value, EPS4D);
}

TEST_F(WheelSlipFromAuxSpeed, invalidWhenSpeedInvalid) {
	Sensor::setMockValue(SensorType::VehicleSpeed, 100);
	Sensor::resetMockValue(SensorType::AuxSpeed1);
	EXPECT_FALSE(Sensor::get(SensorType::WheelSlipRatio).Valid);
}

TEST_F(WheelSlipFromAuxSpeed, multiplierScalesFirstSpeed) {
	engineConfiguration->auxSpeed1Multiplier = 0.5f;
	auto slip = slipFor(200, 100);
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1.0f, slip.Value, EPS4D);
}

// [tag:traction_invalid_slip] With both speeds at zero (standstill) the ratio is undefined.
TEST_F(WheelSlipFromAuxSpeed, bothSpeedsZero) {
	auto slip = slipFor(0, 0);
	// current behavior: 0 / 0 is reported as a valid NaN ratio
	EXPECT_TRUE(slip.Valid);
	EXPECT_TRUE(std::isnan(slip.Value));
}

TEST_F(WheelSlipFromAuxSpeed, secondSpeedZero) {
	auto slip = slipFor(20, 0);
	// current behavior: division by zero is reported as a valid infinite ratio
	EXPECT_TRUE(slip.Valid);
	EXPECT_TRUE(std::isinf(slip.Value));
}

} // namespace
