/*
 * @file launch_control.h
 *
 * @date Mar 23, 2020
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#pragma once

#include "launch_control_state_generated.h"

void initLaunchControl();

/**
 * nullptr when the launch cut mode settings are usable, else a message naming the setting to fix.
 * Invalid settings make the launch fall back to the legacy full cut.
 */
const char* getLaunchCutModeError();
// nullptr when the launch cut distribution settings are usable; invalid ones fall back to Random
const char* getLaunchCutDistributionError();
// refreshConfigErrorState() producer: raises configError() for invalid launch cut settings
bool checkLaunchCutConfigurationError();

enum class LaunchCondition {
	PreLaunch,
	Launch,
	NotMet
};

class LaunchControlBase : public launch_control_state_s {
public:
	LaunchControlBase();
	// Update the state of the launch control system
	void update();

  float getFuelCoefficient() const;
	bool isInsideSpeedCondition() const;
	bool isInsideTpsCondition() const;
	bool isInsideSwitchCondition();
	LaunchCondition calculateRPMLaunchCondition(float rpm);
	LaunchCondition calculateLaunchCondition(float rpm);

	bool isLaunchSparkRpmRetardCondition() const;
	bool isLaunchFuelRpmRetardCondition() const;
	// True while any two-step activity is in progress: pre-launch spark skip window or full launch
	bool isLaunchOrPreLaunchCondition() const;
	bool ownsSharedTrigger() const;

	float getSparkSkipRatio() const { return sparkSkipRatio; }

	// Random per-spark timing offset in degrees while launch holds RPM, else 0 (launchTimingJitter)
	float getTimingJitter() const;

	// The configured cut mode, or FullCut when its settings are invalid (see getLaunchCutModeError)
	launch_cut_mode_e getEffectiveCutMode() const;

private:
	bool isLaunchRpmRetardCondition() const;

	float calculateSparkSkipRatio(float rpm);
	void releaseCutHold();


	float sparkSkipRatio = 0.0f;
};

struct SparkCutDistribution {
	spark_cut_distribution_e mode = spark_cut_distribution_e::Random;
	uint8_t maxConsecutive = 0;
	uint8_t patternSkip = 0;
	uint8_t patternKeep = 0;

	bool operator==(const SparkCutDistribution& other) const {
		return mode == other.mode && maxConsecutive == other.maxConsecutive
			&& patternSkip == other.patternSkip && patternKeep == other.patternKeep;
	}
};

// The hard limiter distribution configured for launch (Random when its settings are invalid)
SparkCutDistribution getLaunchCutDistribution();

/**
 * See also SoftLimiterSandbox.java
 */
class SoftSparkLimiter {
public:
    SoftSparkLimiter(bool p_allowHardCut);
	/**
	 * targetSkipRatio of '0' means 'do not skip', would always return false
	 */
	void setTargetSkipRatio(float ratio) { targetSkipRatio = ratio; }
	[[nodiscard]] float getTargetSkipRatio() const { return targetSkipRatio; }

	// Only the hard limiter uses a distribution; the soft limiter always draws at random.
	void setDistribution(const SparkCutDistribution& distribution);
	[[nodiscard]] const SparkCutDistribution& getDistribution() const { return m_distribution; }

	bool shouldSkip(size_t cylinderIndex = 0);
private:
	bool decideDistributed(size_t cylinderIndex, bool randomSkip);
	bool decidePattern();

    const bool allowHardCut;
	bool wasJustSkipped = false;
	float targetSkipRatio = 0;

	SparkCutDistribution m_distribution;
	uint8_t m_consecutiveSkips[MAX_CYLINDER_COUNT] = {};
	uint16_t m_patternPosition = 0;
};
