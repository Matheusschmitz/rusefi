/*
 * @file burnout.h
 *
 * [tag:burnout_mode] Burnout mode: heat the tyres with the car held (line lock / transbrake).
 *
 * While the burnout input is held (pin or setBurnoutTrigger()) and the entry conditions hold,
 * burnout is active:
 *  - every spark is cut at and above burnoutRpm and returns below burnoutRpm - burnoutRpmHysteresis
 *    (hard limiter request through TorqueReductionArbiter, owner Burnout);
 *  - optional absolute timing (burnoutTiming) overrides launch and flat shift timing;
 *  - fuel is multiplied by 1 + burnoutFuelAdderPercent / 100;
 *  - traction control (timing drop, spark skip, ETB drop) and STFT/LTFT learning are suspended.
 *
 * Conditions (checked continuously): coolant valid and >= burnoutMinClt; vehicle speed below
 * burnoutMaxSpeed (invalid speed refuses unless burnoutAllowWithoutVss); EGT 1 valid and below
 * burnoutMaxEgt when that is set; RPM above zero. Leaving through a fault, the speed limit or
 * burnoutMaxTime latches burnoutNeedsRelease: the input must be released before burnout can
 * start again, so a stuck or held input never re-enters by itself. An input held at or above the
 * speed limit is reported as burnoutInputStuck.
 *
 * The line lock solenoid is not driven by the ECU. The drag sequencer shows BURNOUT while active.
 * Tests: test_burnout.cpp.
 */

#pragma once

#include "burnout_state_generated.h"
#include <rusefi/timer.h>

class BurnoutController : public burnout_state_s, public EngineModule {
public:
	using interface_t = BurnoutController;

	void setDefaultConfiguration() override;
	void onEngineStop() override;

	// called by EngineState::periodicFastCallback before the ignition calculation, see [tag:drag_tc_order]
	void update(efitick_t nowNt);

	bool isActive() const {
		return burnoutActive;
	}

	// hard limiter request, 0 or 1
	float getSparkSkipRatio() const;
	// fuel multiplier, 1 when inactive
	float getFuelCoefficient() const;

private:
	void exit(bool needsRelease);
	bool readInput() const;

	Timer m_activeTimer;
};
