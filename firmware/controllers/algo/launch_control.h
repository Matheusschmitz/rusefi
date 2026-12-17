/*
 * @file launch_control.h
 *
 * @date Mar 23, 2020
 * @author Andrey Belomutskiy, (c) 2012-2020
 */

#pragma once

#include "launch_control_state_generated.h"

void initLaunchControl();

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

private:
	bool isLaunchRpmRetardCondition() const;

	float calculateSparkSkipRatio(float rpm) const;


	float sparkSkipRatio = 0.0f;
};

/**
 * How the hard limiter chooses which sparks to cut for a partial target ratio.
 * A target of 1 or more cuts every spark in every distribution.
 */
enum class spark_cut_distribution_e : uint8_t {
	// independent random draw per spark (legacy)
	Random = 0,
	// random, but never more than maxConsecutive cuts in a row on the same cylinder
	Distributed = 1,
	// cut patternSkip sparks then fire patternKeep sparks, counted over all cylinders, so the cut
	// cylinder rotates whenever the cylinder count is not a multiple of skip + keep
	Pattern = 2,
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
