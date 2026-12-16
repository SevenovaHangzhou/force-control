#include "integ_surface_alignment/core.hpp"

#include <cmath>
#include <limits>
#include <gtest/gtest.h>

namespace sa = integ_surface_alignment;

// Synthetic contact model and controller values; never field defaults.
static sa::Params parameters()
{
  sa::Params p;
  p.gain_roll = p.gain_pitch = 0.1;
  p.moment_deadband_roll = p.moment_deadband_pitch = 0.05;
  p.axial_force_sign = 1;
  p.contact_force_on = 2; p.contact_force_off = 1;
  p.axial_force_min = 2; p.axial_force_max = 8; p.axial_force_limit = 12;
  p.lateral_force_max = p.moment_norm_max = 10;
  p.aligned_moment_roll = p.aligned_moment_pitch = 0.1;
  p.aligned_angular_speed = 0.01;
  p.stable_duration_s = 0.05; p.contact_loss_timeout_s = 0.1;
  p.operation_timeout_s = 30; p.max_dt_s = 0.1; p.wrench_lowpass_hz = 100;
  p.max_angular_speed = 0.1; p.max_angular_acceleration = 1;
  p.max_step_angle = 0.01; p.max_cumulative_angle = 0.5;
  auto & f = p.forward;
  f.enabled = true; f.axis_reference = {1, 0, 0}; f.up_reference = {0, 0, 1};
  f.force_sign = 1; f.target_force_n = 5; f.force_deadband_n = 0.2;
  f.aligned_force_error_n = 0.5; f.force_limit_n = 10;
  f.gain_m_per_n_s = 0.01; f.max_speed_mps = 0.02; f.max_acceleration_mps2 = 0.1;
  f.max_step_m = 0.002; f.max_cumulative_m = 0.2; f.max_offset_m = 0.05;
  f.aligned_speed_mps = 0.002;
  return p;
}

struct Trial
{
  sa::Core core;
  double now{0};
  std::array<double, 3> position{};
  explicit Trial(sa::Params p = parameters()) : core(p) {
    EXPECT_TRUE(core.start(now, {0, 0, 0, 1}, position));
  }
  sa::Result tick(double force = 5, double moment = 0, double normal = 5, double dt = 0.01) {
    now += dt;
    return core.step({{0, 0, normal, moment, 0, 0}, {0, 0, 0, 1}, now, dt, position, force});
  }
  void contact() {
    EXPECT_EQ(tick().phase, sa::Phase::WAIT_SETTLED);
    EXPECT_FALSE(tick().emit);
    EXPECT_TRUE(core.confirm_stopped(now));
  }
};

TEST(Rpz, ContactAndActualStopAreRequiredBeforeEitherCorrection)
{
  Trial t;
  EXPECT_FALSE(t.tick(0, 1, 0).emit);
  EXPECT_EQ(t.core.result().phase, sa::Phase::WAIT_CONTACT);
  EXPECT_EQ(t.tick(3, 1).phase, sa::Phase::WAIT_SETTLED);
  EXPECT_FALSE(t.tick(3, 1).emit);
  ASSERT_TRUE(t.core.confirm_stopped(t.now));
  const auto r = t.tick(3, 1);
  EXPECT_GT(r.delta_forward_m, 0);
  EXPECT_GT(r.delta_rpy[0], 0);
  EXPECT_DOUBLE_EQ(r.delta_rpy[2], 0);
}

TEST(Rpz, PressureBelowAndAboveTargetDriveOppositeDirections)
{
  for (const double force : {3.0, 7.0}) {
    Trial t; t.contact();
    const auto r = t.tick(force);
    EXPECT_GT(r.delta_forward_m * (5 - force), 0);
    EXPECT_TRUE(r.emit);
    EXPECT_DOUBLE_EQ(r.delta_rpy[0], 0);
  }
  auto p = parameters(); p.forward.gain_m_per_n_s = -0.01;
  Trial t(p); t.contact(); EXPECT_LT(t.tick(3).delta_forward_m, 0);
}

TEST(Rpz, ZeroCutoffUsesCurrentPressureAndMoment)
{
  auto p = parameters();
  p.wrench_lowpass_hz = 0.0;
  Trial t(p);
  t.contact();
  const auto rising_pressure = t.tick(7, 1);
  EXPECT_DOUBLE_EQ(rising_pressure.forward_force_n, 7);
  EXPECT_LT(rising_pressure.delta_forward_m, 0);
  EXPECT_GT(rising_pressure.delta_rpy[0], 0);
  EXPECT_DOUBLE_EQ(t.tick(3, -1).forward_force_n, 3);
}

TEST(Rpz, HoldWindowMustContainEntryAndStayWithinProtection)
{
  auto p = parameters();
  p.forward.stop_on_stable_force = true;
  p.seat_average_window_s = 0.2;
  p.seat_hold_min_n = 1.5;
  p.seat_hold_max_n = 9.0;
  EXPECT_TRUE(sa::validate_params(p).empty()) << sa::validate_params(p);
  p.seat_hold_min_n = 3.0;
  EXPECT_FALSE(sa::validate_params(p).empty());
  p.seat_hold_min_n = 1.0;
  EXPECT_FALSE(sa::validate_params(p).empty());
  p.seat_hold_min_n = 1.5;
  p.seat_hold_max_n = 12.0;
  EXPECT_FALSE(sa::validate_params(p).empty());
}

TEST(Rpz, NoBoxTrialHoldsNearLimitAndStillDetectsUnexpectedContact)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.hold_on_search_limit = true;
  p.forward.expect_no_box = true;
  p.forward.approach_offset_limit_m = 0.06;
  p.forward.stop_on_stable_force = true;
  p.wrench_lowpass_hz = 0.0;
  Trial t(p);
  t.position[0] = 0.05999;
  EXPECT_EQ(t.tick(0, 0, 0).reason, "SEARCH_LIMIT_HOLD");
  EXPECT_FALSE(t.core.result().emit);
  EXPECT_EQ(t.tick(0, 0, 0).reason, "SEARCH_LIMIT_HOLD");
  EXPECT_EQ(t.tick(3, 0, 3).phase, sa::Phase::WAIT_CONTACT);
  EXPECT_EQ(t.tick(3, 0, 3).reason, "UNEXPECTED_CONTACT_IN_NO_BOX_TRIAL");

  p.forward.expect_no_box = false;
  Trial dual(p);
  dual.position[0] = 0.05999;
  EXPECT_EQ(dual.tick(0, 0, 0).reason, "SEARCH_LIMIT_HOLD");
  p.forward.hold_on_search_limit = false;
  Trial standard(p);
  standard.position[0] = 0.05999;
  EXPECT_EQ(standard.tick(0, 0, 0).reason, "BOX_NOT_FOUND");
}

TEST(Rpz, EntryWindowAndSuctionHoldPreserveForceProtection)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.hold_on_search_limit = true;
  p.forward.approach_offset_limit_m = 0.06;
  p.forward.stop_on_stable_force = true;
  p.forward.force_limit_n = p.axial_force_limit = 35.;
  p.forward.target_force_n = 15.3;
  p.contact_force_on = 10.;
  p.contact_force_off = 2.;
  p.axial_force_min = 13.;
  p.axial_force_max = 17.;
  p.seat_hold_min_n = 11.;
  p.seat_hold_max_n = 19.;
  p.seat_average_window_s = 0.2;
  p.wrench_lowpass_hz = 0.;
  Trial t(p);
  EXPECT_FALSE(t.core.confirm_suction_hold());
  for (int i = 0; i < 40; ++i) {
    t.tick(12.5, 0, 12.5);
  }
  EXPECT_EQ(t.core.result().phase, sa::Phase::ALIGNING);
  ASSERT_TRUE(t.core.confirm_suction_hold());
  EXPECT_EQ(t.tick(4., 0, 4.).reason, "SUCTION_HOLD");
  EXPECT_FALSE(t.core.result().emit);
  EXPECT_EQ(t.tick(36., 0, 36.).reason, "AXIAL_FORCE_LIMIT");
}

TEST(Rpz, CandidateResumesPressureRegulationAfterLoadChanges)
{
  Trial t; t.contact();
  for (int i = 0; i < 15; ++i) { t.tick(); }
  ASSERT_EQ(t.core.result().phase, sa::Phase::ALIGNED_CANDIDATE);
  const auto r = t.tick(7);
  EXPECT_EQ(r.phase, sa::Phase::ALIGNING);
  EXPECT_LT(r.delta_forward_m, 0);
}

TEST(Rpz, VelocityAccelerationStepAndDisplacementAreBounded)
{
  Trial t; t.contact();
  double prior = 0;
  for (int i = 0; i < 80; ++i) {
    const auto r = t.tick(i < 40 ? 2.5 : 7.5);
    ASSERT_NE(r.phase, sa::Phase::FAULT) << r.reason;
    EXPECT_LE(std::abs(r.forward_velocity_mps), 0.02 + 1e-12);
    EXPECT_LE(std::abs(r.forward_velocity_mps - prior), 0.001 + 1e-12);
    EXPECT_LE(std::abs(r.delta_forward_m), 0.002);
    t.position[0] += r.delta_forward_m;
    prior = r.forward_velocity_mps;
  }
  EXPECT_GT(t.core.result().cumulative_forward_m, std::abs(t.position[0]));
}

TEST(Rpz, RawPeakContactLossAndResetClearAllOutput)
{
  Trial t; t.contact();
  EXPECT_TRUE(t.tick(3, 1).emit);
  EXPECT_EQ(t.tick(11).reason, "FORWARD_FORCE_LIMIT");
  EXPECT_FALSE(t.core.result().emit);
  EXPECT_DOUBLE_EQ(t.core.result().delta_forward_m, 0);
  EXPECT_EQ(t.tick(5).phase, sa::Phase::FAULT);
  t.core.reset();
  EXPECT_TRUE(t.core.start(t.now, {0, 0, 0, 1}, t.position)); t.contact();
  EXPECT_DOUBLE_EQ(t.core.result().cumulative_forward_m, 0);
  for (int i = 0; i < 20; ++i) { EXPECT_FALSE(t.tick(0, 0, 0).emit); }
  EXPECT_EQ(t.core.result().reason, "CONTACT_LOST");
}

TEST(Rpz, ActualAndProposedOffsetAndAbsolutePathBudgetAreIndependent)
{
  Trial t; t.contact(); t.position[0] = 0.051;
  EXPECT_EQ(t.tick(3).reason, "FORWARD_OFFSET_LIMIT");
  Trial u; u.contact(); u.position[0] = 0.05;
  EXPECT_EQ(u.tick(3).reason, "FORWARD_TARGET_OFFSET_LIMIT");
  auto p = parameters();
  p.forward.max_step_m = 0.00001; p.forward.max_offset_m = 0.00002;
  p.forward.max_cumulative_m = 0.00002;
  Trial v(p); v.contact();
  for (int i = 0; i < 10 && v.core.result().phase != sa::Phase::FAULT; ++i) { v.tick(3); }
  EXPECT_EQ(v.core.result().reason, "FORWARD_CUMULATIVE_LIMIT");
}

TEST(Rpz, CompliantBoxConvergesAndRecoversAfterBoxDisplacement)
{
  Trial t; t.contact();
  double box_shift = 0;
  double pressure = 3;
  for (int i = 0; i < 600; ++i) {
    if (i == 300) { box_shift = 0.012; }
    pressure = 3 + 150 * (t.position[0] - box_shift);
    const auto r = t.tick(pressure, 0, pressure);
    ASSERT_NE(r.phase, sa::Phase::FAULT) << r.reason;
    t.position[0] += r.delta_forward_m;
    if (i == 299) { EXPECT_NEAR(pressure, 5, 0.5); }
  }
  EXPECT_NEAR(pressure, 5, 0.5);
  EXPECT_EQ(t.core.result().phase, sa::Phase::ALIGNED_CANDIDATE);
}

TEST(Rpz, NotifiedValvePausesOnTensionAndResumesOnContact)
{
  Trial t;
  EXPECT_FALSE(t.core.notify_valve(15, 0.01));
  t.contact();
  ASSERT_TRUE(t.core.notify_valve(15, 0.01));
  for (int i = 0; i < 20; ++i) {
    const auto result = t.tick(-12, 0, -12);
    EXPECT_EQ(result.reason, "VALVE_CONTACT_PAUSED");
    EXPECT_FALSE(result.emit);
  }
  EXPECT_TRUE(t.tick(4, 0, 4).emit);
  EXPECT_EQ(t.tick(5, 0, -16).reason, "AXIAL_FORCE_LIMIT");
}

TEST(Rpz, ValveBudgetHoldsWithoutIncreasingCompressionLimit)
{
  Trial t;
  t.contact();
  ASSERT_TRUE(t.core.notify_valve(15, 0.000001));
  EXPECT_EQ(t.tick(3, 0, 3).reason, "VALVE_FORWARD_LIMIT_HOLD");
  EXPECT_TRUE(t.core.notify_valve(15, 0.01));
  EXPECT_EQ(t.tick(3, 0, 3).reason, "VALVE_FORWARD_LIMIT_HOLD");
  EXPECT_EQ(t.tick(11, 0, 5).reason, "FORWARD_FORCE_LIMIT");
}

TEST(Rpz, FeedbackPathBudgetMeasuresMotionAndCountsReversals)
{
  auto p = parameters();
  p.forward.cumulative_from_feedback = true;
  p.forward.max_offset_m = 0.03;
  p.forward.max_cumulative_m = 0.03;
  Trial t(p);
  ASSERT_EQ(t.tick(3).phase, sa::Phase::WAIT_SETTLED);
  ASSERT_TRUE(t.core.confirm_stopped(t.now, t.position));
  for (int i = 0; i < 200; ++i) {
    ASSERT_NE(t.tick(3).phase, sa::Phase::FAULT);
  }
  EXPECT_DOUBLE_EQ(t.core.result().cumulative_forward_m, 0.0);
  t.position[0] = 0.021;
  EXPECT_NEAR(t.tick(3).cumulative_forward_m, 0.021, 1e-12);
  t.position[0] = 0.010;
  EXPECT_EQ(t.tick(3).reason, "FORWARD_CUMULATIVE_LIMIT");
}

TEST(Rpz, ContinuousSearchTransitionsWithoutStopAndResetsContactOrigin)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.cumulative_from_feedback = true;
  p.forward.approach_offset_limit_m = .06;
  p.forward.max_offset_m = p.forward.max_cumulative_m = .03;
  p.forward.max_speed_mps = .02;
  p.forward.max_step_m = .0004;
  p.forward.max_acceleration_mps2 = .1;
  p.forward.target_force_n = 15.3;
  p.forward.force_limit_n = p.axial_force_limit = 35.0;
  p.contact_force_on = 4;
  Trial t(p);
  auto result = t.tick(0, 1, 0, .02);
  EXPECT_EQ(result.phase, sa::Phase::WAIT_CONTACT);
  EXPECT_GT(result.forward_velocity_mps, 0);
  EXPECT_DOUBLE_EQ(result.delta_rpy[0], 0);
  t.position[0] = .036;
  EXPECT_EQ(t.tick(7, 1, 7, .02).phase, sa::Phase::WAIT_CONTACT);
  result = t.tick(7, 1, 7, .02);
  EXPECT_EQ(result.phase, sa::Phase::ALIGNING);
  EXPECT_GT(result.forward_velocity_mps, 0);
  EXPECT_DOUBLE_EQ(result.cumulative_forward_m, 0);
}

TEST(Rpz, ReturnMonitorSeparatesApproachAndContactTravelButStillChecksForces)
{
  auto p = parameters();
  p.forward.continuous_search = p.forward.hold_on_search_limit = true;
  p.forward.cumulative_from_feedback = true;
  p.forward.approach_offset_limit_m = .06;
  p.forward.max_offset_m = p.forward.max_cumulative_m = .03;
  p.forward.force_limit_n = p.axial_force_limit = 35.;
  p.forward.target_force_n = 15.3;
  p.contact_force_on = 10.;
  p.axial_force_min = 13.;
  p.axial_force_max = 17.;
  for (const auto overload : {true, false}) {
    Trial t(p);
    EXPECT_FALSE(t.core.monitor_return());
    t.position[0] = .04;
    t.tick(12, 0, 12);
    t.tick(12, 0, 12);
    ASSERT_FALSE(t.core.monitor_return());
    ASSERT_TRUE(t.core.confirm_suction_hold());
    ASSERT_TRUE(t.core.monitor_return());
    t.position[0] = 0.;
    const auto r = t.tick(0, 1, 0);
    ASSERT_EQ(r.reason, "RETURN_MONITOR");
    EXPECT_FALSE(r.emit);
    if (overload) {
      EXPECT_EQ(t.tick(50, 0, 50).phase, sa::Phase::FAULT);
    } else {
      t.position[0] = -.04;
      EXPECT_EQ(t.tick(0, 0, 0).reason, "RETURN_TRAVEL_LIMIT");
    }
    t.core.stop();
    EXPECT_FALSE(t.core.monitor_return());
  }
}

TEST(Rpz, DesignPeriodReservesStepWithoutRelaxingAccelerationOrTimeout)
{
  auto p = parameters();
  auto & f = p.forward;
  f.continuous_search = true;
  f.approach_offset_limit_m = .06;
  f.max_speed_mps = .03;
  f.max_step_m = .0006;
  f.max_acceleration_mps2 = .1;
  f.force_limit_n = p.axial_force_limit = 35.;
  f.target_force_n = 15.3;
  f.gain_m_per_n_s = .002;
  p.contact_force_on = 10.;
  p.axial_force_min = 13.;
  p.axial_force_max = 17.;
  p.wrench_lowpass_hz = 0.;
  for (double reserve : {0., .025}) {
    p.step_budget_dt_s = reserve;
    Trial t(p);
    for (int i=0; i<17; ++i) {
      ASSERT_NE(t.tick(0,0,0,.02).phase, sa::Phase::FAULT);
    }
    const double before = t.core.result().forward_velocity_mps;
    const auto result = t.tick(0,0,0,.022);
    if (reserve == 0.) {
      EXPECT_EQ(result.reason, "FORWARD_STEP_ACCELERATION_CONFLICT");
    } else {
      ASSERT_NE(result.phase, sa::Phase::FAULT);
      EXPECT_NEAR(before, .024, 1e-10);
      EXPECT_LE(std::abs(result.delta_forward_m), f.max_step_m);
      EXPECT_LE(std::abs(result.forward_velocity_mps-before), f.max_acceleration_mps2*.022);
      EXPECT_EQ(t.tick(0,0,0,p.max_dt_s+.001).phase, sa::Phase::FAULT);
    }
  }
  p.step_budget_dt_s = p.max_dt_s+.001;
  EXPECT_FALSE(sa::validate_params(p).empty());
}

TEST(Rpz, ContinuousSearchStopsWithoutBoxAndPreservesWrenchGuard)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.approach_offset_limit_m = .06;
  p.contact_force_on = 4;
  Trial t(p);
  t.position[0] = .06;
  const auto result = t.tick(0, 0, 0, .02);
  EXPECT_EQ(result.reason, "BOX_NOT_FOUND");
  EXPECT_FALSE(result.emit);
  Trial overload(p);
  EXPECT_EQ(overload.tick(100, 0, 100, .02).phase, sa::Phase::FAULT);
}

TEST(Rpz, TwoIndependentWindowsRejectForceRipple)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.stop_on_stable_force = true;
  p.forward.approach_offset_limit_m = 0.06;
  p.forward.target_force_n = 15.3;
  p.forward.force_limit_n = p.axial_force_limit = 35.;
  p.contact_force_on = 10.;
  p.contact_force_off = 2.;
  p.axial_force_min = 13.;
  p.axial_force_max = 17.;
  p.seat_average_window_s = 0.2;
  p.seat_required_windows = 2;
  p.seat_peak_to_peak_n = 5.;
  p.wrench_lowpass_hz = 0.;
  Trial t(p);
  for (int i = 0; i < 35; ++i) {
    const double force = i % 2 ? 11. : 19.;
    EXPECT_NE(t.tick(force, 0., force, .02).phase, sa::Phase::ALIGNED_CANDIDATE);
  }
  ASSERT_TRUE(t.core.result().seat_peak_to_peak_n);
  EXPECT_NEAR(*t.core.result().seat_peak_to_peak_n, 8., 1e-8);
  for (int i = 0; i < 9; ++i) {
    EXPECT_NE(t.tick(15., 0., 15., .02).phase, sa::Phase::ALIGNED_CANDIDATE);
  }
  for (int i = 0; i < 21; ++i) { t.tick(15., 0., 15., .02); }
  EXPECT_EQ(t.core.result().phase, sa::Phase::ALIGNED_CANDIDATE);
}

TEST(Rpz, TopStiffnessUsesMeasuredTravelAndOnlyReducesGain)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.stop_on_stable_force = true;
  p.forward.approach_offset_limit_m = 0.06;
  p.forward.target_force_n = 15.3;
  p.forward.force_limit_n = p.axial_force_limit = 35.;
  p.forward.gain_m_per_n_s = .002;
  p.forward.estimate_top_stiffness = true;
  p.forward.axis_reference = {0., 0., -1.};
  p.contact_force_on = 10.;
  p.contact_force_off = 2.;
  p.axial_force_min = 13.;
  p.axial_force_max = 17.;
  p.seat_average_window_s = .2;
  p.wrench_lowpass_hz = 0.;
  Trial t(p);
  for (int i = 0; i <= 11; ++i) {
    t.position[2] = -i / 3000.;
    t.tick(i, 0., i, .02);
  }
  ASSERT_TRUE(t.core.result().contact_stiffness_n_per_m);
  EXPECT_NEAR(*t.core.result().contact_stiffness_n_per_m, 3000., 1e-6);
  EXPECT_NEAR(t.core.result().forward_gain_m_per_n_s, .0004, 1e-10);
}

TEST(Rpz, ExplicitTopSearchDoesNotRequireStiffnessEstimation)
{
  auto p = parameters();
  p.forward.continuous_search = true;
  p.forward.stop_on_stable_force = true;
  p.forward.approach_offset_limit_m = .06;
  p.forward.surface_mode = sa::SurfaceMode::TOP_SUCTION;
  p.forward.top_search_speed_mps = .001;
  p.forward.axis_reference = {0., 0., -1.};
  ASSERT_TRUE(sa::validate_forward_params(p.forward).empty());
  Trial t(p);
  for (int i = 0; i < 10; ++i) { t.tick(0., 0., 0., .01); }
  const auto & result = t.core.result();
  ASSERT_EQ(result.phase, sa::Phase::WAIT_CONTACT);
  EXPECT_GT(result.forward_velocity_mps, 0.);
  EXPECT_LE(result.forward_velocity_mps, .001);
  EXPECT_FALSE(result.contact_stiffness_n_per_m);
  p.forward.axis_reference = {1., 0., 0.};
  EXPECT_FALSE(sa::validate_forward_params(p.forward).empty());
  p.forward.surface_mode = sa::SurfaceMode::HORIZONTAL_SIDE;
  p.forward.estimate_top_stiffness = true;
  EXPECT_FALSE(sa::validate_forward_params(p.forward).empty());
}
