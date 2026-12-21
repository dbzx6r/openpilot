#pragma once

#include <optional>
#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial);

// deprecated devices
static const std::vector<cereal::PandaState::PandaType> SUPPORTED_PANDA_TYPES = {
  cereal::PandaState::PandaType::RED_PANDA,
  cereal::PandaState::PandaType::TRES,
  cereal::PandaState::PandaType::CUATRO,
};


class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad, cereal::CarParams::Reader published = {},
                           uint64_t started_ns = 0, std::optional<bool> ignition = std::nullopt);
  bool wrxConfigured(cereal::CarParams::Reader cp, uint64_t started_ns) const;
  bool getOffroadMode();

private:
  void updateMultiplexingMode();
  std::vector<std::string> fetchCarParams();
  void setSafetyMode(const std::vector<std::string> &params_string, cereal::CarParams::Reader published);
  void updateWrxStart(bool is_onroad, uint64_t started_ns, std::optional<bool> ignition);
  uint64_t wrx_offroad_ns_ = 0;
  uint64_t wrx_start_ns_ = 0;
  uint64_t wrx_flags_ = 0;
  uint16_t wrx_param_sp_ = 0;
  uint16_t wrx_experience_ = 0;

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  Panda *panda_;
  Params params_;
};
