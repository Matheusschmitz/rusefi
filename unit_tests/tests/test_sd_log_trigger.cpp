/*
 * @file test_sd_log_trigger.cpp
 *
 * Conditional SD logging trigger (phase 1) state machine tests.
 */

#include "pch.h"
#include "sd_log_trigger.h"

TEST(sdLog, unconditionalWhenDisabled) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->sdCardConditionalLogging = false;

	auto m = engine->module<SdLogTrigger>();
	m->onSlowCallback();

	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_UNCONDITIONAL, m->getState());
}

TEST(sdLog, rpmHysteresisAndStopDelay) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->sdCardConditionalLogging = true;
	engineConfiguration->sdLogStartRpm = 4000;
	engineConfiguration->sdLogStopRpm = 3000;
	engineConfiguration->sdLogStopDelay = 2;

	auto m = engine->module<SdLogTrigger>();

	// below start -> not logging
	Sensor::setMockValue(SensorType::Rpm, 1000);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());
	EXPECT_EQ(SD_LOG_WAIT_RPM, m->getState());

	// at/above start -> logging
	Sensor::setMockValue(SensorType::Rpm, 5000);
	m->onSlowCallback();
	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_ACTIVE, m->getState());

	// dead zone (stop <= rpm < start) -> keep logging (hysteresis)
	Sensor::setMockValue(SensorType::Rpm, 3500);
	m->onSlowCallback();
	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_ACTIVE, m->getState());

	// below stop but within the delay -> still logging
	Sensor::setMockValue(SensorType::Rpm, 1000);
	m->onSlowCallback();
	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_STOP_DELAY, m->getState());

	// still below stop after the delay -> stop logging
	eth.moveTimeForwardSec(3);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());
	EXPECT_EQ(SD_LOG_WAIT_RPM, m->getState());
}

TEST(sdLog, secondaryConditionGatesEntry) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->sdCardConditionalLogging = true;
	engineConfiguration->sdLogStartRpm = 4000;
	engineConfiguration->sdLogStopRpm = 3000;
	engineConfiguration->sdLogMinTps = 50;

	auto m = engine->module<SdLogTrigger>();

	// RPM ok but TPS below the minimum -> does not start
	Sensor::setMockValue(SensorType::Rpm, 5000);
	Sensor::setMockValue(SensorType::Tps1, 10);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());
	EXPECT_EQ(SD_LOG_WAIT_COND, m->getState());

	// TPS now above the minimum -> starts
	Sensor::setMockValue(SensorType::Tps1, 80);
	m->onSlowCallback();
	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_ACTIVE, m->getState());

	// secondary conditions gate ENTRY only: TPS dropping does not stop logging while RPM stays up
	Sensor::setMockValue(SensorType::Tps1, 0);
	m->onSlowCallback();
	EXPECT_TRUE(m->shouldLog());
	EXPECT_EQ(SD_LOG_ACTIVE, m->getState());
}

#if EFI_LAUNCH_CONTROL
#include "drag_sequencer.h"

// [tag:sd_log_drag] see sd_log_trigger.h
static void setDragState(drag_state_e state) {
	engine->module<DragSequencer>().unmock().dragState = static_cast<uint8_t>(state);
}

TEST(sdLog, dragRunHoldsTheLog) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	engineConfiguration->sdCardConditionalLogging = true;
	engineConfiguration->sdLogStartRpm = 4000;
	engineConfiguration->sdLogStopRpm = 3000;
	engineConfiguration->sdLogStopDelay = 2;
	engineConfiguration->sdLogDuringDragRun = true;
	auto m = engine->module<SdLogTrigger>();
	Sensor::setMockValue(SensorType::Rpm, 1000);

	setDragState(drag_state_e::Normal);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());

	// burnout at low RPM is below the RPM start: the sequencer starts the log
	for (auto state : { drag_state_e::Burnout, drag_state_e::Staged, drag_state_e::Run }) {
		setDragState(state);
		m->onSlowCallback();
		EXPECT_TRUE(m->shouldLog());
		EXPECT_TRUE(m->isDragLogging());
		EXPECT_EQ(SD_LOG_DRAG, m->getState());
	}

	// end of the run: the stop delay, then the RPM conditions again
	setDragState(drag_state_e::Normal);
	eth.moveTimeForwardSec(1);
	m->onSlowCallback();
	EXPECT_EQ(SD_LOG_DRAG, m->getState());
	eth.moveTimeForwardSec(2);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());
	EXPECT_FALSE(m->isDragLogging());
	EXPECT_EQ(SD_LOG_WAIT_RPM, m->getState());

	// off: the sequencer does not start the log
	engineConfiguration->sdLogDuringDragRun = false;
	setDragState(drag_state_e::Run);
	m->onSlowCallback();
	EXPECT_FALSE(m->shouldLog());
	setDragState(drag_state_e::Normal);
}

TEST(sdLog, dragRunLogRate) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	EXPECT_FALSE(engineConfiguration->sdLogDuringDragRun);
	EXPECT_EQ(100, engineConfiguration->sdCardDragLogFrequency);
	engineConfiguration->sdCardLogFrequency = 50;
	engineConfiguration->sdLogDuringDragRun = true;
	engineConfiguration->sdLogStopDelay = 0;
	auto m = engine->module<SdLogTrigger>();

	// unconditional logging: the rate still rises during a run
	engineConfiguration->sdCardConditionalLogging = false;
	setDragState(drag_state_e::Normal);
	m->onSlowCallback();
	EXPECT_EQ(50, m->getLogFrequency());
	setDragState(drag_state_e::Run);
	m->onSlowCallback();
	EXPECT_EQ(SD_LOG_UNCONDITIONAL, m->getState());
	EXPECT_EQ(100, m->getLogFrequency());

	// zero keeps the normal rate, values are clamped
	engineConfiguration->sdCardDragLogFrequency = 0;
	EXPECT_EQ(50, m->getLogFrequency());
	engineConfiguration->sdCardLogFrequency = 0;
	EXPECT_EQ(1, m->getLogFrequency());

	setDragState(drag_state_e::Normal);
	eth.moveTimeForwardSec(1);
	m->onSlowCallback();
	EXPECT_FALSE(m->isDragLogging());
}
#endif // EFI_LAUNCH_CONTROL
