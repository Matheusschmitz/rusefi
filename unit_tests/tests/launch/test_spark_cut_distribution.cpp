#include "pch.h"

#include "launch_control.h"

namespace {

SparkCutDistribution distributed(uint8_t maxConsecutive) {
	SparkCutDistribution d;
	d.mode = spark_cut_distribution_e::Distributed;
	d.maxConsecutive = maxConsecutive;
	return d;
}

SparkCutDistribution pattern(uint8_t skip, uint8_t keep) {
	SparkCutDistribution d;
	d.mode = spark_cut_distribution_e::Pattern;
	d.patternSkip = skip;
	d.patternKeep = keep;
	return d;
}

TEST(SparkCutDistribution, distributedLimitsConsecutiveCutsPerCylinder) {
	SoftSparkLimiter limiter(true);
	limiter.setDistribution(distributed(2));
	limiter.setTargetSkipRatio(0.95f);

	const size_t cylinders = 4;
	int consecutive[cylinders] = {};
	int maxSeen = 0;
	int skipped = 0;
	const int events = 4000;
	for (int i = 0; i < events; i++) {
		size_t cylinder = i % cylinders;
		if (limiter.shouldSkip(cylinder)) {
			skipped++;
			consecutive[cylinder]++;
			maxSeen = std::max(maxSeen, consecutive[cylinder]);
		} else {
			consecutive[cylinder] = 0;
		}
	}
	EXPECT_EQ(2, maxSeen);
	// still a heavy cut: at most one forced spark per three events of a cylinder
	EXPECT_GT(skipped, events * 6 / 10);
}

TEST(SparkCutDistribution, distributedFollowsRatioWhenCapIsNotReached) {
	SoftSparkLimiter limiter(true);
	limiter.setDistribution(distributed(5));
	limiter.setTargetSkipRatio(0.3f);
	int skipped = 0;
	for (int i = 0; i < 1000; i++) {
		if (limiter.shouldSkip(i % 4)) {
			skipped++;
		}
	}
	EXPECT_GT(skipped, 230);
	EXPECT_LT(skipped, 370);
}

TEST(SparkCutDistribution, patternSkipsThenKeeps) {
	SoftSparkLimiter limiter(true);
	limiter.setDistribution(pattern(1, 2));
	limiter.setTargetSkipRatio(0.5f);

	const bool expected[] = { true, false, false, true, false, false, true };
	for (size_t i = 0; i < efi::size(expected); i++) {
		EXPECT_EQ(expected[i], limiter.shouldSkip(i % 4)) << i;
	}
}

TEST(SparkCutDistribution, patternRestartsWithEachCutEpisode) {
	SoftSparkLimiter limiter(true);
	limiter.setDistribution(pattern(2, 1));
	limiter.setTargetSkipRatio(0.5f);
	EXPECT_TRUE(limiter.shouldSkip());
	EXPECT_TRUE(limiter.shouldSkip());
	EXPECT_FALSE(limiter.shouldSkip());
	EXPECT_TRUE(limiter.shouldSkip());

	limiter.setTargetSkipRatio(0);
	EXPECT_FALSE(limiter.shouldSkip());

	limiter.setTargetSkipRatio(0.5f);
	EXPECT_TRUE(limiter.shouldSkip());
	EXPECT_TRUE(limiter.shouldSkip());
	EXPECT_FALSE(limiter.shouldSkip());
}

TEST(SparkCutDistribution, fullCutIgnoresDistribution) {
	for (auto d : { distributed(1), pattern(1, 3) }) {
		SoftSparkLimiter limiter(true);
		limiter.setDistribution(d);
		limiter.setTargetSkipRatio(1);
		for (int i = 0; i < 100; i++) {
			EXPECT_TRUE(limiter.shouldSkip(i % 4));
		}
	}
}

TEST(SparkCutDistribution, emptyPatternFallsBackToRandom) {
	SoftSparkLimiter limiter(true);
	limiter.setDistribution(pattern(0, 0));
	limiter.setTargetSkipRatio(0.5f);
	int skipped = 0;
	for (int i = 0; i < 1000; i++) {
		if (limiter.shouldSkip()) {
			skipped++;
		}
	}
	EXPECT_GT(skipped, 400);
	EXPECT_LT(skipped, 600);
}

TEST(SparkCutDistribution, softLimiterIgnoresDistribution) {
	SoftSparkLimiter limiter(false);
	limiter.setDistribution(pattern(3, 1));
	limiter.setTargetSkipRatio(0.5f);
	// the soft limiter never cuts two sparks in a row, which a 3/1 pattern would
	bool previous = false;
	for (int i = 0; i < 200; i++) {
		bool skip = limiter.shouldSkip();
		EXPECT_FALSE(previous && skip);
		previous = skip;
	}
}

} // namespace
