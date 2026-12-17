/*
 * @file burnout.cpp
 *
 * See burnout.h for the overview.
 */

#include "pch.h"
#include "burnout.h"

#if EFI_LAUNCH_CONTROL

void BurnoutController::setDefaultConfiguration() {
	engineConfiguration->burnoutEnabled = false;
	engineConfiguration->burnoutActivatePin = Gpio::Unassigned;
	engineConfiguration->burnoutActivatePinMode = PI_DEFAULT;
	engineConfiguration->burnoutRpm = 4000;
	engineConfiguration->burnoutRpmHysteresis = 200;
	engineConfiguration->burnoutTiming = 10;
	engineConfiguration->burnoutMaxSpeed = 40;
	engineConfiguration->burnoutMinClt = 60;
	engineConfiguration->burnoutMaxTime = 10;
}

void BurnoutController::onFastCallback() {
	update(getTimeNowNt());
}

void BurnoutController::onEngineStop() {
	exit(false);
	burnoutNeedsRelease = false;
	burnoutInputStuck = false;
}

void BurnoutController::exit(bool needsRelease) {
	burnoutActive = false;
	burnoutCutActive = false;
	burnoutTime = 0;
	if (needsRelease) {
		burnoutNeedsRelease = true;
	}
}

bool BurnoutController::readInput() const {
	if (engineConfiguration->burnoutActivationMode == burnout_activation_e::Lua) {
		return luaBurnoutRequest;
	}
#if EFI_GPIO_HARDWARE
	return isBrainPinValid(engineConfiguration->burnoutActivatePin)
		&& efiReadPin(engineConfiguration->burnoutActivatePin, engineConfiguration->burnoutActivatePinMode);
#else
	return false;
#endif
}

void BurnoutController::update(efitick_t nowNt) {
	const auto cfg = engineConfiguration;
	if (!cfg->burnoutEnabled) {
		exit(false);
		burnoutInput = false;
		burnoutNeedsRelease = false;
		burnoutInputStuck = false;
		return;
	}

	burnoutInput = readInput();
	if (!burnoutInput) {
		exit(false);
		burnoutNeedsRelease = false;
		burnoutInputStuck = false;
		burnoutTimedOut = false;
		return;
	}

	const auto clt = Sensor::get(SensorType::Clt);
	burnoutCltTooLow = !clt.Valid || clt.Value < cfg->burnoutMinClt;

	const auto speed = Sensor::get(SensorType::VehicleSpeed);
	const bool speedTooHigh = speed.Valid && cfg->burnoutMaxSpeed > 0 && speed.Value >= cfg->burnoutMaxSpeed;
	burnoutSpeedBlocked = speedTooHigh || (!speed.Valid && !cfg->burnoutAllowWithoutVss);

	if (cfg->burnoutMaxEgt > 0) {
		const auto egt = Sensor::get(SensorType::EGT1);
		burnoutEgtFault = !egt.Valid || egt.Value >= cfg->burnoutMaxEgt;
	} else {
		burnoutEgtFault = false;
	}

	const float rpm = Sensor::getOrZero(SensorType::Rpm);
	const bool conditionsOk = !burnoutCltTooLow && !burnoutSpeedBlocked && !burnoutEgtFault && rpm > 0;

	if (!burnoutActive) {
		// an input held while driving is not a burnout request
		burnoutInputStuck = speedTooHigh;
		if (burnoutNeedsRelease || !conditionsOk) {
			return;
		}
		burnoutActive = true;
		burnoutTimedOut = false;
		m_activeTimer.reset(nowNt);
	}

	burnoutTime = m_activeTimer.getElapsedSeconds(nowNt);
	if (!conditionsOk) {
		exit(true);
		burnoutInputStuck = speedTooHigh;
		return;
	}
	if (cfg->burnoutMaxTime > 0 && burnoutTime >= cfg->burnoutMaxTime) {
		burnoutTimedOut = true;
		exit(true);
		return;
	}

	// RPM limiter with hysteresis
	if (rpm >= cfg->burnoutRpm) {
		burnoutCutActive = true;
	} else if (rpm < cfg->burnoutRpm - cfg->burnoutRpmHysteresis) {
		burnoutCutActive = false;
	}
}

float BurnoutController::getSparkSkipRatio() const {
	return burnoutActive && burnoutCutActive ? 1.0f : 0.0f;
}

float BurnoutController::getFuelCoefficient() const {
	if (!burnoutActive) {
		return 1;
	}
	return 1 + engineConfiguration->burnoutFuelAdderPercent / 100.0f;
}

#endif // EFI_LAUNCH_CONTROL
