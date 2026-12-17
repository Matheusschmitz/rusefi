/*
 * @file launch_control.cpp
 *
 *  @date 10. sep. 2019
 *      Author: Ola Ruud
 *      Rework: Patryk Chmura
 */

#include "pch.h"

#if EFI_LAUNCH_CONTROL
#include "boost_control.h"
#include "launch_control.h"
#include "engine_state.h"
#include "tinymt32.h" // TL,DR: basic implementation of 'random'
#include "gppwm_channel_reader.h"

/**
 * We can have active condition from switch or from clutch.
 * In case we are dependent on VSS we just return true.
 */
bool LaunchControlBase::isInsideSwitchCondition() {
	isSwitchActivated = engineConfiguration->launchActivationMode == SWITCH_INPUT_LAUNCH;
	isClutchActivated = engineConfiguration->launchActivationMode == CLUTCH_INPUT_LAUNCH;
	isBrakePedalActivated = engineConfiguration->launchActivationMode == STOP_INPUT_LAUNCH;

	if (isSwitchActivated) {
#if !EFI_SIMULATOR
		if (isBrainPinValid(engineConfiguration->launchActivatePin)) {
			launchActivatePinState = efiReadPin(engineConfiguration->launchActivatePin, engineConfiguration->launchActivatePinMode);
		}
#endif // EFI_PROD_CODE
		return launchActivatePinState;
	} else if (isClutchActivated) {
		return getClutchDownState();
	} else if (isBrakePedalActivated) {
		return getBrakePedalState();
	} else if (engineConfiguration->launchActivationMode == LUA_LAUNCH) {
		return luaLaunchState;
	} else {
		// ALWAYS_ACTIVE_LAUNCH
		return true;
	}
}

/**
 * Returns True when Vehicle speed ALLOWS launch control
 */
bool LaunchControlBase::isInsideSpeedCondition() const {
	if (engineConfiguration->launchSpeedThreshold == 0) {
		return true; // allow launch, speed does not matter
	}

	int speed = Sensor::getOrZero(SensorType::VehicleSpeed);

	return engineConfiguration->launchSpeedThreshold > speed;
}

/**
 * Returns false if TPS is invalid or TPS > preset threshold
 */
bool LaunchControlBase::isInsideTpsCondition() const {
	auto tps = Sensor::get(SensorType::DriverThrottleIntent);

	// Disallow launch without valid TPS
	if (!tps.Valid) {
		return false;
	}

    // todo: should this be 'launchTpsThreshold <= tps.Value' so that nicely calibrated TPS of zero does not prevent launch?
	return engineConfiguration->launchTpsThreshold < tps.Value;
}

LaunchCondition LaunchControlBase::calculateRPMLaunchCondition(const float rpm) {
	if ((engineConfiguration->launchActivationMode == SWITCH_INPUT_LAUNCH)
		&& (engineConfiguration->torqueReductionActivationMode == LAUNCH_BUTTON)
		&& engineConfiguration->torqueReductionEnabled
		&& (engineConfiguration->torqueReductionArmingRpm <= rpm)
	) {
		// We need perform Shift Torque Reduction stuff (see
		// https://github.com/rusefi/rusefi/issues/5608#issuecomment-2391500472 and
		// https://github.com/rusefi/rusefi/issues/5608#issuecomment-2391772899 for details)
		return LaunchCondition::NotMet;
	}

	const int launchRpm = engineConfiguration->launchRpm;
	const int preLaunchRpm = launchRpm - engineConfiguration->launchRpmWindow;
	if (rpm < preLaunchRpm) {
		return LaunchCondition::NotMet;
	} else if (launchRpm <= rpm) {
		return LaunchCondition::Launch;
	} else {
		return LaunchCondition::PreLaunch;
	}
}

LaunchCondition LaunchControlBase::calculateLaunchCondition(const float rpm) {
	const LaunchCondition currentRpmLaunchCondition = calculateRPMLaunchCondition(rpm);

	const bool rawSwitchCondition = isInsideSwitchCondition();
	if (engineConfiguration->launchRpmThreshold > 0) {
		if (!rawSwitchCondition) {
			isLaunchLatched = false;
		} else if (!activateSwitchCondition) {
			isLaunchLatched = (rpm <= engineConfiguration->launchRpmThreshold);
		}
	} else {
		isLaunchLatched = rawSwitchCondition;
	}
	activateSwitchCondition = rawSwitchCondition;

	rpmLaunchCondition = (currentRpmLaunchCondition == LaunchCondition::Launch);
	rpmPreLaunchCondition = (currentRpmLaunchCondition == LaunchCondition::PreLaunch);
	speedCondition = isInsideSpeedCondition();
	tpsCondition = isInsideTpsCondition();

	if(speedCondition && isLaunchLatched && tpsCondition) {
		return currentRpmLaunchCondition;
	} else {
		return LaunchCondition::NotMet;
	}
}

bool LaunchControlBase::ownsSharedTrigger() const {
	// SWITCH_INPUT_LAUNCH + LAUNCH_BUTTON already has its own RPM-based guard in
	// calculateRPMLaunchCondition() that doesn't touch the latch, so it's excluded here.
	const bool sameTrigger =
		engineConfiguration->launchActivationMode == CLUTCH_INPUT_LAUNCH
		&& engineConfiguration->torqueReductionActivationMode == TORQUE_REDUCTION_CLUTCH_DOWN_SWITCH;

	return sameTrigger
		&& engineConfiguration->launchControlEnabled
		&& engineConfiguration->launchRpmThreshold > 0
		&& isLaunchLatched;
}

LaunchControlBase::LaunchControlBase() {
	launchActivatePinState = false;
	isPreLaunchCondition = false;
	isLaunchCondition = false;
}

float LaunchControlBase::getFuelCoefficient() const {
    return 1 + (isLaunchCondition && engineConfiguration->launchControlEnabled ? engineConfiguration->launchFuelAdderPercent / 100.0 : 0);
}

void LaunchControlBase::update() {
	if (!engineConfiguration->launchControlEnabled) {
		// Disabling launch at runtime must not leave a cached launch state or spark skip behind,
		// and re-enabling it must re-arm the activation latch.
		isLaunchCondition = false;
		isPreLaunchCondition = false;
		isLaunchLatched = false;
		sparkSkipRatio = 0;
		return;
	}

	const float rpm = Sensor::getOrZero(SensorType::Rpm);
	const LaunchCondition launchCondition = calculateLaunchCondition(rpm);
	isLaunchCondition = (launchCondition == LaunchCondition::Launch);
	isPreLaunchCondition = (launchCondition == LaunchCondition::PreLaunch);

	//and still recalculate in case user changed the values
	retardThresholdRpm = engineConfiguration->launchRpm;

	sparkSkipRatio = calculateSparkSkipRatio(rpm);
}

bool LaunchControlBase::isLaunchRpmRetardCondition() const {
	return isLaunchCondition && engineConfiguration->launchControlEnabled && (retardThresholdRpm < Sensor::getOrZero(SensorType::Rpm));
}

bool LaunchControlBase::isLaunchOrPreLaunchCondition() const {
	return engineConfiguration->launchControlEnabled && (isLaunchCondition || isPreLaunchCondition);
}

bool LaunchControlBase::isLaunchSparkRpmRetardCondition() const {
	return isLaunchRpmRetardCondition() && engineConfiguration->launchSparkCutEnable;
}

bool LaunchControlBase::isLaunchFuelRpmRetardCondition() const {
	return isLaunchRpmRetardCondition() && engineConfiguration->launchFuelCutEnable;
}

float LaunchControlBase::calculateSparkSkipRatio(const float rpm) const {
	float result = 0.0f;
	if (engineConfiguration->launchControlEnabled && engineConfiguration->launchSparkCutEnable) {
		if (isLaunchCondition) {
			result = 1.0f;
		} else if (isPreLaunchCondition) {
			const int launchRpm = engineConfiguration->launchRpm;
			const int sparkSkipStartRpm = launchRpm - engineConfiguration->launchRpmWindow;
			if (sparkSkipStartRpm <= rpm) {
				const float initialIgnitionCutRatio = engineConfiguration->initialIgnitionCutPercent / 100.0f;
				const int sparkSkipEndRpm = launchRpm - engineConfiguration->launchCorrectionsEndRpm;
				const float finalIgnitionCutRatio = engineConfiguration->finalIgnitionCutPercentBeforeLaunch / 100.0f;
				result = interpolateClamped(sparkSkipStartRpm, initialIgnitionCutRatio, sparkSkipEndRpm, finalIgnitionCutRatio, rpm);
			}
		}
	}
	return result;
}

SoftSparkLimiter::SoftSparkLimiter(const bool p_allowHardCut)
	: allowHardCut(p_allowHardCut) {
#if EFI_UNIT_TEST
    initLaunchControl();
#endif // EFI_UNIT_TEST
}

static tinymt32_t tinymt;

void SoftSparkLimiter::setDistribution(const SparkCutDistribution& distribution) {
	if (distribution == m_distribution) {
		return;
	}
	m_distribution = distribution;
	m_patternPosition = 0;
	for (auto& count : m_consecutiveSkips) {
		count = 0;
	}
}

bool SoftSparkLimiter::decideDistributed(size_t cylinderIndex, bool randomSkip) {
	uint8_t& consecutive = m_consecutiveSkips[cylinderIndex < MAX_CYLINDER_COUNT ? cylinderIndex : 0];
	const uint8_t maxConsecutive = m_distribution.maxConsecutive;
	const bool skip = randomSkip && (maxConsecutive == 0 || consecutive < maxConsecutive);
	consecutive = skip ? consecutive + 1 : 0;
	return skip;
}

bool SoftSparkLimiter::decidePattern() {
	const int period = m_distribution.patternSkip + m_distribution.patternKeep;
	const bool skip = (m_patternPosition % period) < m_distribution.patternSkip;
	m_patternPosition = (m_patternPosition + 1) % period;
	return skip;
}

bool SoftSparkLimiter::shouldSkip(size_t cylinderIndex)  {
	if (targetSkipRatio == 0 || (!allowHardCut && wasJustSkipped)) {
		wasJustSkipped = false;
		// a new cut episode starts its pattern from the beginning
		m_patternPosition = 0;
		return false;
	}

	if (allowHardCut && targetSkipRatio < 1) {
		if (m_distribution.mode == spark_cut_distribution_e::Pattern
			&& m_distribution.patternSkip + m_distribution.patternKeep > 0) {
			wasJustSkipped = decidePattern();
			return wasJustSkipped;
		}
		if (m_distribution.mode == spark_cut_distribution_e::Distributed) {
			const bool randomSkip = tinymt32_generate_float(&tinymt) < targetSkipRatio;
			wasJustSkipped = decideDistributed(cylinderIndex, randomSkip);
			return wasJustSkipped;
		}
	}

	float random = tinymt32_generate_float(&tinymt);
	wasJustSkipped = random < (allowHardCut ? 1 : 2) * targetSkipRatio;
	return wasJustSkipped;
}

void initLaunchControl() {
    tinymt32_init(&tinymt, 1345135);
}

#endif /* EFI_LAUNCH_CONTROL */
