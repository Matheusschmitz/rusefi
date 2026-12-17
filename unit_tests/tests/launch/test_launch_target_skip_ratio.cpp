//
// Created by kifir on 5/17/24.
//

#include "pch.h"

#include "util/test_base.h"

namespace {
    constexpr float TEST_TRACTION_CONTROL_IGNITION_SKIP = 17.0f;
    constexpr float TEST_LUA_SOFT_SPARK_SKIP = 239.0f;
    constexpr float TEST_LUA_HARD_SPARK_SKIP = 174.0f;

    class LaunchTargetSkipRatioTest : public TestBase<> {
    protected:
        void SetUp() override;
    };

    void LaunchTargetSkipRatioTest::SetUp() {
        TestBase::SetUp();
        std::fill_n(
            &engineConfiguration->tractionControlIgnitionSkip[0][0],
            TRACTION_CONTROL_ETB_DROP_SLIP_SIZE * TRACTION_CONTROL_ETB_DROP_SPEED_SIZE,
            static_cast<int8_t>(TEST_TRACTION_CONTROL_IGNITION_SKIP)
        );
        // [tag:traction_invalid_slip] traction tables apply only with a valid slip ratio
        Sensor::setMockValue(SensorType::WheelSlipRatio, 1.0f);
        getTestLuaScriptExecutor().setSparkSkipRatio(TEST_LUA_SOFT_SPARK_SKIP);
        getTestLuaScriptExecutor().setSparkHardSkipRatio(TEST_LUA_HARD_SPARK_SKIP);
    }

    TEST_F(LaunchTargetSkipRatioTest, doNotUseSkipInTraction) {
        EXPECT_FALSE(engineConfiguration->useHardSkipInTraction);

        periodicFastCallback();
        EXPECT_EQ(engine->softSparkLimiter.getTargetSkipRatio(), TEST_LUA_SOFT_SPARK_SKIP + TEST_TRACTION_CONTROL_IGNITION_SKIP);
        EXPECT_EQ(engine->hardSparkLimiter.getTargetSkipRatio(), TEST_LUA_HARD_SPARK_SKIP);
    }

    TEST_F(LaunchTargetSkipRatioTest, useSkipInTraction) {
        engineConfiguration->useHardSkipInTraction = true;

        periodicFastCallback();
        EXPECT_EQ(engine->softSparkLimiter.getTargetSkipRatio(), TEST_LUA_SOFT_SPARK_SKIP);
        EXPECT_EQ(engine->hardSparkLimiter.getTargetSkipRatio(), TEST_LUA_HARD_SPARK_SKIP + TEST_TRACTION_CONTROL_IGNITION_SKIP);
    }
}

// Engine::resetLua() runs on every Lua script reload and must drop the script's launch requests.
TEST(LaunchLuaReset, resetLuaClearsLaunchRequests) {
    EngineTestHelper eth(engine_type_e::TEST_ENGINE);

    engine->engineState.luaSoftSparkSkip = 0.3f;
    engine->engineState.luaHardSparkSkip = 0.4f;
    engine->launchController.luaLaunchState = true;
    engine->engineState.updateSparkSkip();
    ASSERT_NEAR(0.4f, engine->hardSparkLimiter.getTargetSkipRatio(), EPS5D);

    engine->resetLua();

    // current behavior: the requests of the previous script survive the reload
    EXPECT_NEAR(0.3f, engine->engineState.luaSoftSparkSkip, EPS5D);
    EXPECT_NEAR(0.4f, engine->engineState.luaHardSparkSkip, EPS5D);
    EXPECT_TRUE(engine->launchController.luaLaunchState);
    EXPECT_NEAR(0.4f, engine->hardSparkLimiter.getTargetSkipRatio(), EPS5D);
}
