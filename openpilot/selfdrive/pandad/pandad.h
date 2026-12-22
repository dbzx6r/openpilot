#pragma once

#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

class SubMaster;

void pandad_main_thread(std::string serial);
bool mads_engaged(SubMaster &sm, uint64_t now);
void fill_panda_state(cereal::PandaState::Builder &ps, cereal::PandaState::PandaType hw_type, const health_t &health);
void log_wrx_tx(cereal::PeripheralState::Builder &ps, const health_t &health,
                const std::function<std::optional<WrxTxStats>(bool factory)> &read_stats);

class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad);

private:
  void updateMultiplexingMode();
  std::string fetchCarParams();
  void setSafetyMode(const std::string &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  Panda *panda_;
  Params params_;
};
