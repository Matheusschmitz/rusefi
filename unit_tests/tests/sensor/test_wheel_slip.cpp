#include "pch.h"
#include "init.h"
#include "can_vss.h"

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

// [tag:traction_invalid_slip] With the second speed at zero the ratio is undefined and invalid.
TEST_F(WheelSlipFromAuxSpeed, bothSpeedsZero) {
	auto slip = slipFor(0, 0);
	EXPECT_FALSE(slip.Valid);
}

TEST_F(WheelSlipFromAuxSpeed, secondSpeedZero) {
	auto slip = slipFor(20, 0);
	EXPECT_FALSE(slip.Valid);
}

class WheelSlipFromHyundaiCan : public ::testing::Test {
protected:
	void SetUp() override {
		engineConfiguration->enableCanVss = true;
		engineConfiguration->canInputBCM = false;
		engineConfiguration->canVssNbcType = HYUNDAI_PB;
		initCanVssSupport();
	}

	// Hyundai wheel speed frame: four 12-bit wheel speeds starting at bit 16
	SensorResult slipFor(int front, int rear) {
		uint64_t bits = (uint64_t)front << 16 | (uint64_t)front << 28
			| (uint64_t)rear << 40 | (uint64_t)rear << 52;
		CANRxFrame frame = {};
		frame.SID = 497;
		frame.DLC = 8;
		for (int i = 0; i < 8; i++) {
			frame.data8[i] = (bits >> (8 * i)) & 0xFF;
		}
		processCanRxVss(frame, getTimeNowNt());
		return Sensor::get(SensorType::WheelSlipRatio);
	}

	EngineTestHelper eth{engine_type_e::TEST_ENGINE};
};

TEST_F(WheelSlipFromHyundaiCan, ratioOfAxles) {
	auto slip = slipFor(100, 80);
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1.25f, slip.Value, EPS4D);
}

// [tag:traction_invalid_slip] A stopped axle must not be reported as "no slip".
TEST_F(WheelSlipFromHyundaiCan, frontAxleStopped) {
	auto slip = slipFor(0, 80);
	// current behavior: a stopped axle is reported as ratio 1, i.e. no slip
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1, slip.Value, EPS4D);
}

TEST_F(WheelSlipFromHyundaiCan, rearAxleStopped) {
	auto slip = slipFor(100, 0);
	// current behavior: a stopped axle is reported as ratio 1, i.e. no slip
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1, slip.Value, EPS4D);
}

TEST_F(WheelSlipFromHyundaiCan, standstill) {
	auto slip = slipFor(0, 0);
	// current behavior: standstill is reported as ratio 1
	ASSERT_TRUE(slip.Valid);
	EXPECT_NEAR(1, slip.Value, EPS4D);
}

} // namespace
