#include "integ_surface_alignment/forward.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace integ_surface_alignment
{
namespace
{

// Synthetic geometry and limits only; none are commissioning parameters.
ForwardParams forward_params()
{
  ForwardParams params;
  params.enabled = true;
  params.axis_reference = {1.0, 0.0, 0.0};
  params.up_reference = {0.0, 0.0, 1.0};
  params.force_sign = 1.0;
  params.target_force_n = 5.0;
  params.force_deadband_n = 0.5;
  params.aligned_force_error_n = 0.5;
  params.force_limit_n = 10.0;
  params.gain_m_per_n_s = 0.01;
  params.max_speed_mps = 0.1;
  params.max_acceleration_mps2 = 0.2;
  params.max_step_m = 0.02;
  params.max_cumulative_m = 0.2;
  params.max_offset_m = 0.1;
  params.aligned_speed_mps = 0.005;
  return params;
}

constexpr std::array<double, 4> identity{0.0, 0.0, 0.0, 1.0};
constexpr std::array<double, 3> position{1.0, 2.0, 3.0};
constexpr std::array<double, 3> no_rotation{};
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double nan = std::numeric_limits<double>::quiet_NaN();

TEST(ForwardGeometry, DisabledParametersAreUnusedButDoNotPermitTranslationOrProjection)
{
  ForwardParams params;
  EXPECT_TRUE(validate_forward_params(params).empty());
  params.axis_reference = {nan, infinity, 0.0};
  params.gain_m_per_n_s = nan;
  EXPECT_TRUE(validate_forward_params(params).empty());
  const auto target = compose_target_preview(params, position, identity, no_rotation, 0.0);
  EXPECT_EQ(target.position, position);
  EXPECT_EQ(target.delta_translation, no_rotation);
  EXPECT_EQ(target.orientation_xyzw, identity);
  EXPECT_THROW(compose_target_preview(params, position, identity, no_rotation, 1e-20), std::invalid_argument);
  EXPECT_THROW(project_forward_force(params, identity, {}), std::invalid_argument);
}

TEST(ForwardGeometry, EnabledConfigurationRequiresExplicitPhysicalFields)
{
  ForwardParams params;
  params.enabled = true;
  EXPECT_FALSE(validate_forward_params(params).empty());
  EXPECT_TRUE(validate_forward_params(forward_params()).empty());
  constexpr double ForwardParams::* positive_fields[] = {
    &ForwardParams::target_force_n, &ForwardParams::force_deadband_n, &ForwardParams::force_limit_n,
    &ForwardParams::aligned_force_error_n,
    &ForwardParams::max_speed_mps, &ForwardParams::max_acceleration_mps2, &ForwardParams::max_step_m,
    &ForwardParams::max_cumulative_m, &ForwardParams::max_offset_m, &ForwardParams::aligned_speed_mps};
  for (const auto field : positive_fields) {
    for (const double value : {0.0, -1.0, infinity, nan}) {
      params = forward_params();
      params.*field = value;
      EXPECT_FALSE(validate_forward_params(params).empty());
    }
  }
  for (const double value : {0.0, infinity, nan}) {
    params = forward_params();
    params.gain_m_per_n_s = value;
    EXPECT_FALSE(validate_forward_params(params).empty());
  }
  for (const double value : {0.0, 2.0, infinity, nan}) {
    params = forward_params();
    params.force_sign = value;
    EXPECT_FALSE(validate_forward_params(params).empty());
  }
  params = forward_params();
  params.force_sign = -1.0;
  params.gain_m_per_n_s = -0.01;
  EXPECT_TRUE(validate_forward_params(params).empty());
}

TEST(ForwardGeometry, ForwardAndUpMustBeFiniteUnitOrthogonalVectors)
{
  for (const auto axis : {std::array<double, 3>{}, std::array<double, 3>{2.0, 0.0, 0.0},
      std::array<double, 3>{nan, 0.0, 0.0}, std::array<double, 3>{infinity, 0.0, 0.0}})
  {
    auto params = forward_params();
    params.axis_reference = axis;
    EXPECT_FALSE(validate_forward_params(params).empty());
    params = forward_params();
    params.up_reference = axis;
    EXPECT_FALSE(validate_forward_params(params).empty());
  }
  auto params = forward_params();
  params.up_reference = params.axis_reference;
  EXPECT_FALSE(validate_forward_params(params).empty());
  params = forward_params();
  params.axis_reference = {1.0 + 0.5e-6, 0.0, 0.0};
  EXPECT_TRUE(validate_forward_params(params).empty());
  const auto target = compose_target_preview(params, {}, identity, {}, params.max_step_m);
  EXPECT_DOUBLE_EQ(target.delta_translation[0], params.max_step_m);
  params.axis_reference = {1.0 + 2e-6, 0.0, 0.0};
  EXPECT_FALSE(validate_forward_params(params).empty());
}

TEST(ForwardGeometry, PressureAndMotionIntervalsAreConsistent)
{
  auto params = forward_params();
  params.target_force_n = params.force_deadband_n;
  EXPECT_TRUE(validate_forward_params(params).empty());
  params.target_force_n = params.force_limit_n - params.force_deadband_n;
  EXPECT_TRUE(validate_forward_params(params).empty());
  params.target_force_n += 0.01;
  EXPECT_FALSE(validate_forward_params(params).empty());
  params = forward_params();
  params.target_force_n = params.force_deadband_n - 0.01;
  EXPECT_FALSE(validate_forward_params(params).empty());
  params = forward_params();
  params.max_step_m = params.max_offset_m + 0.01;
  EXPECT_FALSE(validate_forward_params(params).empty());
  params = forward_params();
  params.max_offset_m = params.max_cumulative_m + 0.01;
  EXPECT_FALSE(validate_forward_params(params).empty());
  params = forward_params();
  params.aligned_speed_mps = params.max_speed_mps + 0.01;
  EXPECT_FALSE(validate_forward_params(params).empty());
}

TEST(ForwardGeometry, ForceUsesMeasuredCupOrientationAndExplicitCompressionSign)
{
  auto params = forward_params();
  const double s = std::sqrt(0.5);
  const std::array<double, 4> pitch_90{0.0, s, 0.0, s};
  const std::array<double, 6> wrench{0.0, 0.0, 3.0, 1.0, 2.0, 3.0};
  EXPECT_NEAR(project_forward_force(params, pitch_90, wrench), 3.0, 1e-14);
  EXPECT_DOUBLE_EQ(project_forward_force(params, identity, wrench), 0.0);
  params.force_sign = -1.0;
  EXPECT_NEAR(project_forward_force(params, pitch_90, wrench), -3.0, 1e-14);
  // A 120-degree rotation around (1,1,1) maps cup z to reference x.
  params.force_sign = 1.0;
  EXPECT_NEAR(project_forward_force(params, {0.5, 0.5, 0.5, 0.5}, {2, 3, 5, 7, 8, 9}), 5.0, 1e-14);
}

TEST(ForwardGeometry, PureForwardAndBackwardTranslationPreserveOrientation)
{
  const auto params = forward_params();
  for (const double distance : {params.max_step_m, -params.max_step_m}) {
    const auto target = compose_target_preview(params, position, identity, no_rotation, distance);
    EXPECT_DOUBLE_EQ(target.position[0], position[0] + distance);
    EXPECT_DOUBLE_EQ(target.position[1], position[1]);
    EXPECT_DOUBLE_EQ(target.position[2], position[2]);
    EXPECT_EQ(target.orientation_xyzw, identity);
  }
}

TEST(ForwardGeometry, HeadingDirectionDoesNotRotateWithTheCup)
{
  auto params = forward_params();
  const double s = std::sqrt(0.5);
  params.axis_reference = {s, s, 0.0};
  const auto a = compose_target_preview(params, position, identity, {}, 0.01);
  const auto b = compose_target_preview(params, position, {0.0, s, 0.0, s}, {}, 0.01);
  EXPECT_EQ(a.delta_translation, b.delta_translation);
  EXPECT_EQ(a.position, b.position);
  EXPECT_NEAR(a.delta_translation[0], 0.01 * s, 1e-15);
  EXPECT_NEAR(a.delta_translation[1], 0.01 * s, 1e-15);
  EXPECT_DOUBLE_EQ(a.delta_translation[2], 0.0);
}

TEST(ForwardGeometry, CombinedTargetUsesCurrentThenPitchThenRoll)
{
  const auto params = forward_params();
  const double s = std::sqrt(0.5);
  const double half_pi = std::acos(-1.0) / 2.0;
  // Rz(90) * Ry(90) * Rx(90) = Ry(90), while changing the order gives a different target.
  const auto target = compose_target_preview(
    params, position, {0.0, 0.0, s, s}, {half_pi, half_pi, 0.0}, 0.01);
  EXPECT_DOUBLE_EQ(target.position[0], 1.01);
  EXPECT_DOUBLE_EQ(target.position[1], 2.0);
  EXPECT_DOUBLE_EQ(target.position[2], 3.0);
  EXPECT_NEAR(target.orientation_xyzw[0], 0.0, 1e-14);
  EXPECT_NEAR(target.orientation_xyzw[1], s, 1e-14);
  EXPECT_NEAR(target.orientation_xyzw[2], 0.0, 1e-14);
  EXPECT_NEAR(target.orientation_xyzw[3], s, 1e-14);
}

TEST(ForwardGeometry, DisabledForwardStillAllowsLocalRotation)
{
  const double half_pi = std::acos(-1.0) / 2.0;
  const double s = std::sqrt(0.5);
  const auto target = compose_target_preview({}, position, identity, {half_pi, 0.0, 0.0}, 0.0);
  EXPECT_EQ(target.position, position);
  EXPECT_NEAR(target.orientation_xyzw[0], s, 1e-14);
  EXPECT_NEAR(target.orientation_xyzw[3], s, 1e-14);
}

TEST(ForwardGeometry, RejectsInvalidQuaternionWrenchAndCompositionInputs)
{
  const auto params = forward_params();
  for (const auto q : {std::array<double, 4>{}, std::array<double, 4>{0.0, 0.0, 0.0, 2.0},
      std::array<double, 4>{nan, 0.0, 0.0, 1.0}, std::array<double, 4>{0.0, 0.0, 0.0, infinity}})
  {
    EXPECT_THROW(project_forward_force(params, q, {}), std::invalid_argument);
    EXPECT_THROW(compose_target_preview(params, position, q, {}, 0.0), std::invalid_argument);
  }
  for (std::size_t i = 0; i < 6U; ++i) {
    std::array<double, 6> wrench{};
    wrench[i] = nan;
    EXPECT_THROW(project_forward_force(params, identity, wrench), std::invalid_argument);
  }
  for (std::size_t i = 0; i < 3U; ++i) {
    auto point = position;
    point[i] = infinity;
    EXPECT_THROW(compose_target_preview(params, point, identity, {}, 0.0), std::invalid_argument);
    std::array<double, 3> delta{};
    delta[i] = nan;
    EXPECT_THROW(compose_target_preview(params, position, identity, delta, 0.0), std::invalid_argument);
  }
  EXPECT_THROW(compose_target_preview(params, position, identity, {0.0, 0.0, 1e-12}, 0.0), std::invalid_argument);
  EXPECT_THROW(compose_target_preview(params, position, identity, {}, nan), std::invalid_argument);
  EXPECT_THROW(compose_target_preview(params, position, identity, {}, infinity), std::invalid_argument);
  EXPECT_THROW(compose_target_preview(params, position, identity, {}, params.max_step_m + 1e-9), std::invalid_argument);
  EXPECT_THROW(compose_target_preview(params, position, identity, {}, -params.max_step_m - 1e-9), std::invalid_argument);
}

TEST(ForwardGeometry, BothOperationsRejectInvalidEnabledConfiguration)
{
  auto params = forward_params();
  params.max_step_m = 0.0;
  EXPECT_THROW(project_forward_force(params, identity, {}), std::invalid_argument);
  EXPECT_THROW(compose_target_preview(params, position, identity, {}, 0.0), std::invalid_argument);
}

TEST(ForwardGeometry, NonfiniteArithmeticResultsAreRejected)
{
  auto params = forward_params();
  const double largest = std::numeric_limits<double>::max();
  params.max_step_m = params.max_offset_m = params.max_cumulative_m = largest;
  EXPECT_THROW(compose_target_preview(params, {largest, 0.0, 0.0}, identity, {}, largest), std::invalid_argument);
  const double eighth_turn = std::acos(-1.0) / 8.0;
  EXPECT_THROW(project_forward_force(
    params, {0.0, 0.0, -std::sin(eighth_turn), std::cos(eighth_turn)},
    {largest, largest, 0.0, 0.0, 0.0, 0.0}), std::invalid_argument);
}

}  // namespace
}  // namespace integ_surface_alignment
