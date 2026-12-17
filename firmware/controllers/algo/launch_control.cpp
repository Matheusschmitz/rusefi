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

static tinymt32_t tinymt;
// separate generator: the jitter is drawn when a spark is prepared, not on the trigger edge
static tinymt32_t jitterTinymt;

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
		releaseCutHold();
		return;
	}

	const float rpm = Sensor::getOrZero(SensorType::Rpm);
	const LaunchCondition launchCondition = calculateLaunchCondition(rpm);
	isLaunchCondition = (launchCondition == LaunchCondition::Launch);
	isPreLaunchCondition = (launchCondition == LaunchCondition::PreLaunch);

	//and still recalculate in case user changed the values
	retardThresholdRpm = engineConfiguration->launchRpm;
	launchCutConfigInvalid = getLaunchCutModeError() != nullptr;
	sparkCutThresholdRpm = getEffectiveCutMode() == launch_cut_mode_e::FullCut
		? engineConfiguration->launchRpm
		: engineConfiguration->launchRpm + engineConfiguration->launchCutFullAbove;

	sparkSkipRatio = calculateSparkSkipRatio(rpm);
}

float LaunchControlBase::getTimingJitter() const {
	const float jitter = engineConfiguration->launchTimingJitter;
	if (jitter <= 0 || !engineConfiguration->launchControlEnabled
		|| !(isLaunchCondition || launchCutHoldActive)) {
		return 0;
	}
	return jitter * (2 * tinymt32_generate_float(&jitterTinymt) - 1);
}

launch_cut_mode_e LaunchControlBase::getEffectiveCutMode() const {
	if (getLaunchCutModeError() != nullptr) {
		return launch_cut_mode_e::FullCut;
	}
	return engineConfiguration->launchCutMode;
}

bool LaunchControlBase::isLaunchRpmRetardCondition() const {
	return isLaunchCondition && engineConfiguration->launchControlEnabled && (retardThresholdRpm < Sensor::getOrZero(SensorType::Rpm));
}

bool LaunchControlBase::isLaunchOrPreLaunchCondition() const {
	return engineConfiguration->launchControlEnabled && (isLaunchCondition || isPreLaunchCondition);
}

bool LaunchControlBase::isLaunchSparkRpmRetardCondition() const {
	// Partial cut modes cut through the spark limiter; this full cut is only their safety ceiling.
	return isLaunchCondition && engineConfiguration->launchControlEnabled
		&& engineConfiguration->launchSparkCutEnable
		&& (sparkCutThresholdRpm < Sensor::getOrZero(SensorType::Rpm));
}

bool LaunchControlBase::isLaunchFuelRpmRetardCondition() const {
	return isLaunchRpmRetardCondition() && engineConfiguration->launchFuelCutEnable;
}

void LaunchControlBase::releaseCutHold() {
	launchCutHoldActive = false;
	launchCutHysteresis = 0;
}

/**
 * [tag:launch_cut_modes] Launch cut modes change how the two-step holds Launch RPM, and with it
 * the exhaust sound:
 * - Full cut (legacy): every spark is cut at Launch RPM.
 * - Proportional: the cut share follows launchCutCurve over the RPM above Launch RPM.
 * - Random hysteresis: full cut from Launch RPM until RPM falls below Launch RPM minus a
 *   hysteresis drawn at random for each cut, so the on/off rhythm is irregular.
 * The partial modes keep firing above Launch RPM, so the LimpManager full cut moves up to
 * Launch RPM + launchCutFullAbove (sparkCutThresholdRpm) as a safety ceiling; zero is rejected.
 * launchCutDistribution then picks which sparks a partial cut removes (TorqueReductionArbiter
 * applies it while launch owns the cut). Invalid settings fall back to Full cut / Random and
 * raise a config error (checkLaunchCutConfigurationError). Tests: test_launch_cut_modes.cpp.
 */
float LaunchControlBase::calculateSparkSkipRatio(const float rpm) {
	if (!engineConfiguration->launchControlEnabled || !engineConfiguration->launchSparkCutEnable) {
		releaseCutHold();
		return 0;
	}

	const launch_cut_mode_e mode = getEffectiveCutMode();
	const int launchRpm = engineConfiguration->launchRpm;

	if (mode == launch_cut_mode_e::Hysteresis) {
		if (isLaunchCondition && !launchCutHoldActive) {
			launchCutHoldActive = true;
			const float minimum = engineConfiguration->launchCutHysteresisMin;
			const float maximum = engineConfiguration->launchCutHysteresisMax;
			launchCutHysteresis = minimum + (maximum - minimum) * tinymt32_generate_float(&tinymt);
		}
		if (launchCutHoldActive) {
			const bool stillActive = isLaunchCondition || isPreLaunchCondition;
			if (stillActive && rpm >= launchRpm - launchCutHysteresis) {
				return 1;
			}
			releaseCutHold();
		}
	} else {
		releaseCutHold();
	}

	if (isLaunchCondition) {
		if (mode == launch_cut_mode_e::Proportional) {
			const float aboveLaunch = rpm - launchRpm;
			return interpolate2d(aboveLaunch, engineConfiguration->launchCutCurveBins,
				engineConfiguration->launchCutCurve) / 100.0f;
		}
		return 1;
	}

	if (isPreLaunchCondition) {
		const int sparkSkipStartRpm = launchRpm - engineConfiguration->launchRpmWindow;
		if (sparkSkipStartRpm <= rpm) {
			const float initialIgnitionCutRatio = engineConfiguration->initialIgnitionCutPercent / 100.0f;
			const int sparkSkipEndRpm = launchRpm - engineConfiguration->launchCorrectionsEndRpm;
			const float finalIgnitionCutRatio = engineConfiguration->finalIgnitionCutPercentBeforeLaunch / 100.0f;
			return interpolateClamped(sparkSkipStartRpm, initialIgnitionCutRatio, sparkSkipEndRpm, finalIgnitionCutRatio, rpm);
		}
	}
	return 0;
}

const char* getLaunchCutModeError() {
	const launch_cut_mode_e mode = engineConfiguration->launchCutMode;
	if (mode == launch_cut_mode_e::FullCut) {
		return nullptr;
	}
	if (mode != launch_cut_mode_e::Proportional && mode != launch_cut_mode_e::Hysteresis) {
		return "Launch Cut Mode: unknown mode - using Full cut";
	}
	if (engineConfiguration->launchCutFullAbove == 0) {
		return "Launch Cut Mode: Full Cut Above must not be zero - using Full cut";
	}
	if (mode == launch_cut_mode_e::Proportional) {
		const auto& bins = engineConfiguration->launchCutCurveBins;
		for (size_t i = 1; i < efi::size(bins); i++) {
			if (bins[i] <= bins[i - 1]) {
				return "Launch Cut Curve: RPM above launch must increase - using Full cut";
			}
		}
	}
	if (mode == launch_cut_mode_e::Hysteresis
		&& engineConfiguration->launchCutHysteresisMin > engineConfiguration->launchCutHysteresisMax) {
		return "Launch Cut Hysteresis: Min is above Max - using Full cut";
	}
	return nullptr;
}

const char* getLaunchCutDistributionError() {
	const spark_cut_distribution_e distribution = engineConfiguration->launchCutDistribution;
	if (distribution == spark_cut_distribution_e::Random
		|| distribution == spark_cut_distribution_e::Distributed) {
		return nullptr;
	}
	if (distribution != spark_cut_distribution_e::Pattern) {
		return "Launch Cut Distribution: unknown distribution - using Random";
	}
	if (engineConfiguration->launchCutPatternSkip == 0 || engineConfiguration->launchCutPatternKeep == 0) {
		return "Launch Cut Distribution: Pattern Skip and Pattern Keep must not be zero - using Random";
	}
	return nullptr;
}

bool checkLaunchCutConfigurationError() {
#if EFI_UNIT_TEST
	// some error-handling tests run without a configuration
	if (engineConfiguration == nullptr) {
		return false;
	}
#endif // EFI_UNIT_TEST
	if (!engineConfiguration->launchControlEnabled || !engineConfiguration->launchSparkCutEnable) {
		return false;
	}
	const char* error = getLaunchCutModeError();
	if (error == nullptr) {
		error = getLaunchCutDistributionError();
	}
	if (error == nullptr) {
		return false;
	}
	configError("%s", error);
	return true;
}

SparkCutDistribution getLaunchCutDistribution() {
	SparkCutDistribution distribution;
	if (getLaunchCutDistributionError() != nullptr) {
		return distribution;
	}
	distribution.mode = engineConfiguration->launchCutDistribution;
	distribution.maxConsecutive = engineConfiguration->launchCutMaxConsecutive;
	distribution.patternSkip = engineConfiguration->launchCutPatternSkip;
	distribution.patternKeep = engineConfiguration->launchCutPatternKeep;
	return distribution;
}

SoftSparkLimiter::SoftSparkLimiter(const bool p_allowHardCut)
	: allowHardCut(p_allowHardCut) {
#if EFI_UNIT_TEST
    initLaunchControl();
#endif // EFI_UNIT_TEST
}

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
    tinymt32_init(&jitterTinymt, 2654435);
}

#endif /* EFI_LAUNCH_CONTROL */
