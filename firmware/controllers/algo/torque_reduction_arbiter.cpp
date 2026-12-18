/**
 * @file torque_reduction_arbiter.cpp
 */

#include "pch.h"

#include "torque_reduction_arbiter.h"

SparkCutDecision arbitrateSparkCut(const SparkCutRequests& requests, bool tractionUsesHardLimiter) {
	SparkCutDecision result;

	result.softRatio = requests.luaSoft;
	result.hardRatio = requests.luaHard;
	// [tag:drag_traction_max] the drag traction controls react to the same spin: the strongest wins
	const float tractionRatio = requests.traction + std::max({ requests.engineAccel,
		requests.passiveTraction, requests.activeTraction });
	if (tractionUsesHardLimiter) {
		result.hardRatio += tractionRatio;
	} else {
		result.softRatio += tractionRatio;
	}
	/*
	 * Launch, rolling launch and shift torque reduction only use the hard limiter (see
	 * https://github.com/rusefi/rusefi/issues/6566#issuecomment-2153149902).
	 */
	result.hardRatio += requests.launch + requests.shiftTorqueReduction + requests.rollingLaunch
		+ requests.burnout + requests.gearLimit;

	// Ties go to the earlier entry: the function the driver armed explicitly wins over the
	// corrections that act on top of it.
	const struct {
		TorqueReductionOwner owner;
		float value;
	} contributions[] = {
		{ TorqueReductionOwner::Burnout, requests.burnout },
		{ TorqueReductionOwner::Launch, requests.launch },
		{ TorqueReductionOwner::RollingLaunch, requests.rollingLaunch },
		{ TorqueReductionOwner::ShiftTorqueReduction, requests.shiftTorqueReduction },
		{ TorqueReductionOwner::Gear, requests.gearLimit },
		{ TorqueReductionOwner::PassiveTraction, requests.passiveTraction },
		{ TorqueReductionOwner::EngineAccel, requests.engineAccel },
		{ TorqueReductionOwner::ActiveTraction, requests.activeTraction },
		{ TorqueReductionOwner::Traction, requests.traction },
		{ TorqueReductionOwner::Lua, requests.luaSoft + requests.luaHard },
	};
	float largest = 0;
	for (const auto& contribution : contributions) {
		if (contribution.value > largest) {
			largest = contribution.value;
			result.owner = contribution.owner;
		}
	}

	return result;
}

void TorqueReductionArbiter::updateSparkCut(const SparkCutRequests& requests) {
	m_sparkCut = arbitrateSparkCut(requests, engineConfiguration->useHardSkipInTraction);

#if EFI_LAUNCH_CONTROL
	engine->softSparkLimiter.setTargetSkipRatio(m_sparkCut.softRatio);
	engine->hardSparkLimiter.setTargetSkipRatio(m_sparkCut.hardRatio);
	// [tag:launch_cut_modes] the launch cut distribution applies only while launch owns the cut,
	// or rolling launch when it opts in
	const bool launchDistribution = m_sparkCut.owner == TorqueReductionOwner::Launch
		|| (m_sparkCut.owner == TorqueReductionOwner::RollingLaunch
			&& engineConfiguration->rollingLaunchUseLaunchCutDistribution);
	engine->hardSparkLimiter.setDistribution(launchDistribution
		? getLaunchCutDistribution()
		: SparkCutDistribution{});
#endif // EFI_LAUNCH_CONTROL

	engine->engineState.torqueReductionSoftSparkCut = 100 * m_sparkCut.softRatio;
	engine->engineState.torqueReductionHardSparkCut = 100 * m_sparkCut.hardRatio;
	engine->engineState.torqueReductionSparkCutOwner = static_cast<uint8_t>(m_sparkCut.owner);
}

void TorqueReductionArbiter::startTimingUpdate() {
	m_timingOverride = TorqueReductionOwner::None;
	m_timingRetardOwner = TorqueReductionOwner::None;
	m_largestTimingRetard = 0;
	publishTimingOwner();
}

void TorqueReductionArbiter::reportTimingOverride(TorqueReductionOwner owner) {
	m_timingOverride = owner;
	publishTimingOwner();
}

void TorqueReductionArbiter::reportTimingRetard(TorqueReductionOwner owner, float retardDegrees) {
	if (retardDegrees > m_largestTimingRetard) {
		m_largestTimingRetard = retardDegrees;
		m_timingRetardOwner = owner;
		publishTimingOwner();
	}
}

TorqueReductionOwner TorqueReductionArbiter::getTimingOwner() const {
	return m_timingOverride != TorqueReductionOwner::None ? m_timingOverride : m_timingRetardOwner;
}

void TorqueReductionArbiter::publishTimingOwner() {
	engine->engineState.torqueReductionTimingOwner = static_cast<uint8_t>(getTimingOwner());
}
