#include "selfdrive/pandad/pandad.h"

#include <ctime>

#include "selfdrive/pandad/wrx_command_router.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

bool PandaSafety::wrxConfigured(cereal::CarParams::Reader cp, uint64_t started_ns) const {
  return started_ns && started_ns == wrx_start_ns_ && safety_configured_ && wrx_param_sp_ && WrxCommandRouter::profile(cp) &&
         wrx_flags_ == cp.getFlags() && wrx_experience_ == cp.getAlternativeExperience() && wrx_param_sp_ == WrxCommandRouter::safety_param_sp(cp);
}

// hardwared uses CLOCK_MONOTONIC for deviceState.startedMonoTime.
static uint64_t wrx_monotonic_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

// A restarted daemon must see a real ignition-off sample before it can
// accept a later start. An unavailable health or device sample disarms it.
void PandaSafety::updateWrxStart(bool is_onroad, uint64_t started_ns, std::optional<bool> ignition) {
  if (!ignition || (is_onroad && !*ignition) || (!is_onroad && started_ns)) {
    wrx_offroad_ns_ = wrx_start_ns_ = 0;
    return;
  }
  if (!is_onroad) {
    wrx_start_ns_ = 0;
    // Ignition may rise before hardwared reports started. Keep the last
    // observed off sample, but never count forced offroad as ignition off.
    if (!*ignition) wrx_offroad_ns_ = wrx_monotonic_ns();
  } else if (wrx_offroad_ns_) {
    wrx_start_ns_ = started_ns > wrx_offroad_ns_ && started_ns <= wrx_monotonic_ns() ? started_ns : 0;
    wrx_offroad_ns_ = 0;
  } else if (started_ns != wrx_start_ns_) {
    wrx_start_ns_ = 0;
  }
}

void PandaSafety::configureSafetyMode(bool is_onroad, cereal::CarParams::Reader published,
                                      uint64_t started_ns, std::optional<bool> ignition) {
  updateWrxStart(is_onroad, started_ns, ignition);
  if (is_onroad && wrx_param_sp_ && !wrxConfigured(published, started_ns)) {
    // Do not reopen this session if a lost input later recovers. The
    // health handler already requested NO_OUTPUT on known ignition loss.
    wrx_param_sp_ = 0;
    if (ignition.value_or(true)) panda_->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT, 0, true);
  }
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params[0].size());
      LOGW("got %lu bytes CarParamsSP", car_params[1].size());
      setSafetyMode(car_params, published);
      safety_configured_ = true;
    }
  } else if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    wrx_param_sp_ = 0;
    log_once_ = false;
  }
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    const uint16_t safety_param = obd_multiplexing_requested ? 0U : 1U;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

// TODO-SP: Use structs instead of vector
std::vector<std::string> PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }

  std::string car_params = params_.get("CarParams");
  std::string car_params_sp = params_.get("CarParamsSP");
  if (car_params.empty() || car_params_sp.empty()) {
    return {};
  }
  return {car_params, car_params_sp};
}

// TODO-SP: Use structs instead of vector
void PandaSafety::setSafetyMode(const std::vector<std::string> &params_string, cereal::CarParams::Reader published) {
  AlignedBuffer aligned_buf;
  AlignedBuffer aligned_buf_sp;

  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string[0].data(), params_string[0].size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  capnp::FlatArrayMessageReader cmsg_sp(aligned_buf_sp.align(params_string[1].data(), params_string[1].size()));
  cereal::CarParamsSP::Reader car_params_sp = cmsg_sp.getRoot<cereal::CarParamsSP>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();
  uint16_t safety_param_sp = car_params_sp.getSafetyParam();

  using Model = cereal::CarParams::SafetyModel;
  if (!safety_configs.size()) {
    panda_->set_safety_model(Model::NO_OUTPUT);
    return;
  }
  const auto safety_model = safety_configs[0].getSafetyModel();
  uint16_t safety_param = safety_configs[0].getSafetyParam();

  LOGW("setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d", (int)safety_model, safety_param, alternative_experience, safety_param_sp);
  if (safety_model == Model::SUBARU && (safety_param & 16U)) {  // SubaruSafetyFlags.WRX_CANDIDATE
    // A mismatched parameter pair, device or failed control transfer
    // cannot leave a previously configured safety policy in service.
    // Consume only after both serialized profiles are available. An
    // unsuccessful setup also consumes this ignition's single attempt.
    const std::string session = params_.get("WrxTestSession");
    if (session.empty() || params_.remove("WrxTestSession") != 0 || !wrx_start_ns_ ||
        !WrxCommandRouter::session_matches(session, wrx_start_ns_, alternative_experience) ||
        !WrxCommandRouter::matches(published, car_params, safety_param_sp) ||
        !panda_->set_alternative_experience(alternative_experience, safety_param_sp, true) ||
        !panda_->set_safety_model(safety_model, safety_param, true)) {
      panda_->set_safety_model(Model::NO_OUTPUT, 0, true);
      return;
    }
    wrx_flags_ = car_params.getFlags();
    wrx_param_sp_ = safety_param_sp;
    wrx_experience_ = alternative_experience;
  } else {
    panda_->set_alternative_experience(alternative_experience, safety_param_sp);
    panda_->set_safety_model(safety_model, safety_param);
  }
}

bool PandaSafety::getOffroadMode() {
  auto offroad_mode = params_.getBool("OffroadMode");
  return offroad_mode;
}
