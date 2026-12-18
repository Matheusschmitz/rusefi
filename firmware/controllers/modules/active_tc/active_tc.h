/*
 * @file active_tc.h
 *
 * [tag:active_tc] Active (closed loop) traction control by wheel slip.
 *
 *  - slip % from WheelSlipRatio: (ratio - 1) x 100, or (1 / ratio - 1) x 100 with
 *    activeTcSlipInverted. An invalid ratio (or 0 when inverted) disables the controller
 *    (activeTcSlipInvalid); engine acceleration and passive traction control are independent and
 *    keep working.
 *  - target: activeTcTargetTable by drag gear (fallback gear when unknown) and vehicle speed,
 *    scaled by the Lua knob setTractionKnob(0..100 %, 100 after a script reload).
 *  - reduction (0..200 %) = P x error + integral + D x slip rate. It rises at once and returns at
 *    activeTcRecoveryRate. 0..100 % retards timing up to activeTcMaxRetard, 100..200 % cuts sparks
 *    up to activeTcMaxCut through the torque reduction arbiter (owner ActiveTraction, traction
 *    limiter selection).
 *  - armed only during the drag RUN unless activeTcOutsideRun; never during burnout, below
 *    activeTcMinSpeed or with invalid speed.
 * While enabled it replaces the open loop traction timing and spark skip tables (the ETB drop
 * table stays). Tests: test_active_tc.cpp.
 */

#pragma once

#include "active_tc_state_generated.h"

class ActiveTractionControl : public active_tc_state_s, public EngineModule {
public:
	using interface_t = ActiveTractionControl;

	void setDefaultConfiguration() override;
	void onEngineStop() override;

	// called by EngineState::periodicFastCallback before the ignition calculation, see [tag:drag_tc_order]
	void update(efitick_t nowNt);

	// 0..100 % of the target, from Lua
	void setKnob(float percent);
	void resetLua();

	// spark limiter request, 0..1
	float getSparkSkipRatio() const;
	// degrees of timing removed, >= 0
	float getTimingRetard() const;

private:
	void reset();

	float m_knob = 100;
	float m_integral = 0;
	float m_prevSlip = 0;
	// low 32 bits of the tick: refreshed on every update or cleared by reset(), so the interval
	// stays far below the wrap. Saves CCM on F4, see [tag:drag_ccm_budget].
	uint32_t m_prevNt = 0;
	bool m_hasPrevious = false;
};
