#include "golden_left_chain.hpp"
#include "integ_wrench_compensation/backend.hpp"
#include "integ_wrench_compensation/detail/online_bias_policy.hpp"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

namespace iw = integ_wrench_compensation;
namespace fs = std::filesystem;

void check(bool condition, const std::string & message)
{
  if (!condition) {throw std::runtime_error(message);}
}

std::string status(const iw::CompensationBackend & backend, const std::string & key)
{
  for (const auto & item : backend.session_status()) {
    if (item.first == key) {return item.second;}
  }
  throw std::runtime_error("Missing status key: " + key);
}

int main(int argc, char ** argv)
{
  try {
    check(argc == 2, "Provide the offline fixture directory");
    const fs::path fixture(argv[1]);
    iw::BackendConfiguration config;
    config.sensor_name = "left_wrist_force_sensor";
    config.sensor_frame = "left_ft_sensor_link";
    config.online_bias_policy = true;
    for (int i = 1; i <= 7; ++i) {
      config.joint_names.emplace_back("left_joint" + std::to_string(i));
    }
    config.model_resource = (fixture / "left_sensor_chain.urdf").string();
    config.calibration_resource = (fixture / "online_calibration.json").string();
    config.payload_resource = (fixture / "online_payload.json").string();
    std::string reason;
    auto backend = iw::create_backend(config, reason);
    check(static_cast<bool>(backend), "Backend creation failed: " + reason);
    backend->reset_session(1);
    const auto & pose = golden::kPoses[1];
    iw::AlignedSample sample;
    sample.generation = 1;
    sample.stamp_ns = 1'000'000'000;
    sample.positions.assign(pose.q.begin(), pose.q.end());
    const auto feed = [&](std::int64_t dt, double fx) {
        ++sample.sample_counter;
        sample.stamp_ns += dt;
        sample.measured_wrench = pose.gravity;
        sample.measured_wrench[0] += fx;
        backend->observe_preparation_sample(sample);
      };
    const auto capture = [&](int samples, double fx) {
        for (int i = 0; i < samples; ++i) {feed(2'000'000, fx);}
      };
    const auto minute = iw::detail::kMinuteNs;
    feed(2'000'000, 0.0);
    check(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::StartupQuick),
      "Startup capture admission");
    capture(5, 0.0);
    check(!backend->qualified(1, reason) && reason == "CAPTURING_BIAS", "5 samples must not qualify");
    capture(2501, 0.0);
    check(backend->qualified(1, reason), "5 seconds must qualify");

    double last_bias = 0.0;
    double peak = 0.0;
    for (int interval = 1; interval <= 24; ++interval) {
      const double next_bias = interval * 2.0 / 3.0;
      for (int reading = 1; reading <= 6000; ++reading) {
        const double drift = last_bias + (next_bias - last_bias) * reading / 6000.0;
        feed(200'000'000, drift);
        const auto net = backend->evaluate(sample);
        check(net.has_value(), "Net wrench expired during 8-hour simulation");
        peak = std::max(peak, std::abs(net->sensor[0]));
      }
      check(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::OnlineRefresh),
        "Accepted refresh admission");
      capture(1002, next_bias);
      check(status(*backend, "bias_generation") == std::to_string(interval + 1),
        "Refresh must advance the generation");
      last_bias = next_bias;
    }
    check(peak < 1.0, "Drift after 20 minutes exceeds the replay limit");

    check(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::OnlineRefresh),
      "Jump capture admission");
    capture(1002, last_bias + 5.0);
    check(status(*backend, "bias_capture") == "REJECTED:BIAS_JUMP", "Reject +5 N spike");
    check(status(*backend, "bias_generation") == "25", "Jump must retain previous generation");
    check(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::OnlineRefresh),
      "Cancelled capture admission");
    capture(400, last_bias + 0.1);
    backend->cancel_bias_refresh();
    capture(1000, last_bias + 0.1);
    check(status(*backend, "bias_capture") == "REJECTED:NO_CONTACT_PERMISSION_LOST",
      "Lost permission must reject halfway capture");
    check(status(*backend, "bias_generation") == "25", "Cancellation must retain previous generation");
    const auto bias_stamp = std::stoll(status(*backend, "bias_stamp_ns"));
    const auto expiry = bias_stamp + 90 * minute;
    while (sample.stamp_ns + 200'000'000 < expiry) {feed(200'000'000, last_bias);}
    feed(expiry - sample.stamp_ns - 1, last_bias);
    check(backend->qualified(1, reason), "Bias expires too early");
    feed(1, last_bias);
    check(!backend->qualified(1, reason) && reason == "BIAS_EXPIRED", "90-minute deadline");
    check(status(*backend, "preview_valid") == "true", "Expired observation should remain diagnosable");
    check(!backend->evaluate(sample), "Expired input must stop control output");
    check(backend->request_bias_capture(reason, iw::CompensationBackend::BiasCapture::OnlineRefresh),
      "Expired bias must admit a new refresh");
    capture(1002, last_bias);
    check(backend->qualified(1, reason), "New refresh must restore validity");
    std::cout << "PASS 5 s startup, 24 refreshes under 2 N/h simulated drift, peak " << peak
              << " N, jump rejection, cancellation, 90-minute expiry, recovery\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
