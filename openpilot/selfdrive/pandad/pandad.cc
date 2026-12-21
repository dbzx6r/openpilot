#include "selfdrive/pandad/pandad.h"
#include "selfdrive/pandad/wrx_probe.h"
#include "selfdrive/pandad/wrx_command_router.h"

#include <array>
#include <atomic>
#include <bitset>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <memory>
#include <system_error>
#include <thread>
#include <utility>

#include "openpilot/cereal/gen/cpp/car.capnp.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "openpilot/cereal/services.h"
#include "common/ratekeeper.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "common/hardware/hw.h"

#define MAX_IR_PANDA_VAL 50
#define CUTOFF_IL 400
#define SATURATE_IL 1000

ExitHandler do_exit;

bool process_mads_heartbeat(SubMaster *sm) {
  const auto &mads = (*sm)["selfdriveStateSP"].getSelfdriveStateSP().getMads();
  return sm->allAliveAndValid({"selfdriveStateSP"}) && mads.getEnabled();
}

Panda *connect(std::string serial) {
  std::unique_ptr<Panda> panda;
  try {
    panda = std::make_unique<Panda>(serial);
  } catch (std::exception &e) {
    return nullptr;
  }

  // common panda config
  if (getenv("BOARDD_LOOPBACK")) {
    panda->set_loopback(true);
  }

  for (int i = 0; i < PANDA_CAN_CNT; i++) {
    panda->set_can_fd_auto(i, true);
  }

  bool is_supported_panda = std::find(SUPPORTED_PANDA_TYPES.begin(), SUPPORTED_PANDA_TYPES.end(), panda->hw_type) != SUPPORTED_PANDA_TYPES.end();

  if (!is_supported_panda) {
    LOGW("panda %s is not supported (hw_type: %i), skipping firmware check...", panda->hw_serial().c_str(), static_cast<uint16_t>(panda->hw_type));
    return panda.release();
  }

  panda->firmware_matched = panda->up_to_date();
  if (!panda->firmware_matched && !getenv("BOARDD_SKIP_FW_CHECK")) {
    throw std::runtime_error("Panda firmware out of date. Run pandad.py to update.");
  }

  return panda.release();
}

// A displaced msgq publisher can lose the CAN or health stream while
// still receiving commands. A full local write is not a reader ACK.
static bool publish_complete(PubMaster &pm, const char *name, MessageBuilder &msg) {
  auto bytes = msg.toBytes();
  return pm.send(name, bytes.begin(), bytes.size()) == static_cast<int>(bytes.size());
}

void can_send_thread(Panda *panda, bool fake_send, WrxCommandRouter &commands) {
  util::set_thread_name("pandad_can_send");

  AlignedBuffer aligned_buf;
  std::unique_ptr<SubSocket> subscriber(SubSocket::create("sendcan", false, services.at("sendcan").queue_size));
  assert(subscriber != NULL);
  subscriber->setTimeout(100);
  PubMaster receipts({"wrxStageReceipt"});
  auto publish = [&](const WrxStageReceipt &receipt) {
    MessageBuilder msg;
    auto event = msg.initEvent();
    if (!receipt.current(event.getLogMonoTime())) return false;
    receipt.write(event.initWrxStageReceipt());
    return publish_complete(receipts, "wrxStageReceipt", msg);
  };

  // run as fast as messages come in
  while (!do_exit) {
    std::unique_ptr<Message> msg(subscriber->receive());
    if (!msg) {
      continue;
    }

    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(msg.get()));
    cereal::Event::Reader event = cmsg.getRoot<cereal::Event>();

    // This path uses the originating camera and decision clocks. Even
    // rejected WRX events must never reach the general CAN transmitter.
    if (commands.consume_and_publish(event, publish)) continue;

    // Don't send if older than 1 second
    if ((nanos_since_boot() - event.getLogMonoTime() < 1e9) && !fake_send) {
      panda->can_send(event.getSendcan());
    } else {
      LOGE("sendcan too old to send: %" PRIu64 ", %" PRIu64, nanos_since_boot(), event.getLogMonoTime());
    }
  }
}

bool can_recv(Panda *panda, PubMaster *pm, WrxProbe &probe, WrxCommandRouter &commands,
              WrxCanSchedule *schedule = nullptr, uint64_t read_start = 0) {
  static std::vector<can_frame> raw_can_data;
  {
    raw_can_data.clear();
    WrxBatch batch;
    WrxDeliveryLog delivery;
    bool valid = panda->can_receive(raw_can_data, &batch, &delivery);

    MessageBuilder msg;
    auto evt = msg.initEvent();
    evt.setValid(valid);
    probe.receive(batch, evt.getLogMonoTime(), valid, read_start);
    uint64_t skipped = 0;
    const auto selected = commands.receive(batch, evt.getLogMonoTime(), valid, &skipped, schedule, read_start);
    if (selected) evt.setWrxSelectedCameraMonoTime(selected);
    if (skipped) evt.setWrxSkippedCameraMonoTime(skipped);
    auto canData = evt.initCan(raw_can_data.size());
    for (size_t i = 0; i < raw_can_data.size(); ++i) {
      canData[i].setAddress(raw_can_data[i].address);
      canData[i].setDat(kj::arrayPtr((uint8_t*)raw_can_data[i].dat.data(), raw_can_data[i].dat.size()));
      canData[i].setSrc(raw_can_data[i].src);
    }
    delivery.write(evt, batch);
    if (!publish_complete(*pm, "can", msg)) {
      commands.stop();
      return false;
    }
    return valid && batch.debug_slot();
  }
}

void fill_panda_state(cereal::PandaState::Builder &ps, cereal::PandaState::PandaType hw_type, const health_t &health) {
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);
  ps.setUptime(health.uptime_pkt);
  ps.setSafetyTxBlocked(health.safety_tx_blocked_pkt);
  ps.setSafetyRxInvalid(health.safety_rx_invalid_pkt);
  ps.setIgnitionLine((health.flags_pkt & HEALTH_FLAG_IGNITION_LINE) != 0U);
  ps.setIgnitionCan((health.flags_pkt & HEALTH_FLAG_IGNITION_CAN) != 0U);
  ps.setControlsAllowed((health.flags_pkt & HEALTH_FLAG_CONTROLS_ALLOWED) != 0U);
  ps.setTxBufferOverflow(health.tx_buffer_overflow_pkt);
  ps.setRxBufferOverflow(health.rx_buffer_overflow_pkt);
  ps.setPandaType(hw_type);
  ps.setSafetyModel(cereal::CarParams::SafetyModel(health.safety_mode_pkt));
  ps.setSafetyParam(health.safety_param_pkt);
  ps.setFaultStatus(cereal::PandaState::FaultStatus(health.fault_status_pkt));
  ps.setPowerSaveEnabled((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U);
  ps.setHeartbeatLost((health.flags_pkt & HEALTH_FLAG_HEARTBEAT_LOST) != 0U);
  ps.setAlternativeExperience(health.alternative_experience_pkt);
  ps.setHarnessStatus(cereal::PandaState::HarnessStatus(health.car_harness_status_pkt));
  ps.setInterruptLoad(health.interrupt_load_pkt / 255.0f);
  ps.setFanPower(health.fan_power);
  ps.setSafetyRxChecksInvalid((health.flags_pkt & HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID) != 0U);
  ps.setNmiReset((health.flags_pkt & HEALTH_FLAG_NMI_RESET) != 0U);
  ps.setHardfaultReset((health.flags_pkt & HEALTH_FLAG_HARDFAULT_RESET) != 0U);
  ps.setSpiErrorCount(health.spi_error_count_pkt);
  ps.setSbu1Voltage(health.sbu1_voltage_mV / 1000.0f);
  ps.setSbu2Voltage(health.sbu2_voltage_mV / 1000.0f);
  ps.setSoundOutputLevel(health.sound_output_level_pkt);
  ps.setControlsAllowedLateral(health.controls_allowed_sp_pkt & 1);
  ps.setControlsAllowedLongitudinal((health.controls_allowed_sp_pkt >> 1) & 1);
}

void fill_panda_can_state(cereal::PandaState::PandaCanState::Builder &cs, const can_health_t &can_health) {
  cs.setBusOff((bool)can_health.bus_off);
  cs.setBusOffCnt(can_health.bus_off_cnt);
  cs.setErrorWarning((bool)can_health.error_warning);
  cs.setErrorPassive((bool)can_health.error_passive);
  cs.setLastError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_error));
  cs.setLastStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_stored_error));
  cs.setLastDataError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_error));
  cs.setLastDataStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_stored_error));
  cs.setReceiveErrorCnt(can_health.receive_error_cnt);
  cs.setTransmitErrorCnt(can_health.transmit_error_cnt);
  cs.setTotalErrorCnt(can_health.total_error_cnt);
  cs.setTotalTxLostCnt(can_health.total_tx_lost_cnt);
  cs.setTotalRxLostCnt(can_health.total_rx_lost_cnt);
  cs.setTotalTxCnt(can_health.total_tx_cnt);
  cs.setTotalRxCnt(can_health.total_rx_cnt);
  cs.setTotalFwdCnt(can_health.total_fwd_cnt);
  cs.setCanSpeed(can_health.can_speed);
  cs.setCanDataSpeed(can_health.can_data_speed);
  cs.setCanfdEnabled(can_health.canfd_enabled);
  cs.setBrsEnabled(can_health.brs_enabled);
  cs.setCanfdNonIso(can_health.canfd_non_iso);
  cs.setIrq0CallRate(can_health.irq0_call_rate);
  cs.setIrq1CallRate(can_health.irq1_call_rate);
  cs.setIrq2CallRate(can_health.irq2_call_rate);
  cs.setCanCoreResetCnt(can_health.can_core_reset_cnt);
  cs.setTotalTxChecksumErrorCnt(can_health.total_tx_checksum_error_cnt);
}

std::optional<bool> send_panda_states(PubMaster *pm, Panda *panda, bool is_onroad, bool spoofing_started, bool always_offroad,
                                     WrxProbe &probe, bool probe_eligible, WrxCommandRouter &commands,
                                     cereal::CarParams::Reader cp, bool eligible, bool engaged, bool engaged_mads) {
  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto pss = evt.initPandaStates(1);

  auto health_opt = panda->get_state();
  if (!health_opt) {
    return std::nullopt;
  }

  health_t health = *health_opt;

  std::array<can_health_t, PANDA_CAN_CNT> can_health{};
  for (uint32_t i = 0; i < PANDA_CAN_CNT; i++) {
    auto can_health_opt = panda->get_can_state(i);
    if (!can_health_opt) {
      return std::nullopt;
    }
    can_health[i] = *can_health_opt;
  }

  if (spoofing_started) {
    health.flags_pkt |= HEALTH_FLAG_IGNITION_LINE;
  }

  bool ignition_local = ((health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U) && !always_offroad;

  // Make sure CAN buses are live: safety_setter_thread does not work if Panda CAN are silent and there is only one other CAN node
  if (health.safety_mode_pkt == (uint8_t)(cereal::CarParams::SafetyModel::SILENT)) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  bool power_save_desired = !ignition_local;
  if (((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U) != power_save_desired) {
    panda->set_power_saving(power_save_desired);
  }

  // set safety mode to NO_OUTPUT when car is off or we're not onroad. ELM327 is an alternative if we want to leverage athenad/connect
  bool should_close_relay = !ignition_local || !is_onroad;
  const bool wrx_board = WrxCommandRouter::board_profile(health);
  // The board can apply a mode change even if its ACK and the immediate
  // disarm were lost. A later health report can request NO_OUTPUT again,
  // but cannot authorize OPEN or restore the consumed ignition request.
  const bool unbound = wrx_board && !eligible && commands.state() == WrxCommandRouter::State::UNAVAILABLE;
  if ((should_close_relay || unbound) && (health.safety_mode_pkt != (uint8_t)(cereal::CarParams::SafetyModel::NO_OUTPUT))) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT, 0, wrx_board);
  }

  // OPEN requires a heartbeat in the *current* safety mode. A mode
  // transition resets the board binding, including its heartbeat flag.
  const bool heartbeat = wrx_board && panda->send_heartbeat(!unbound && engaged, !unbound && engaged_mads, true);
  const auto status = commands.configure(is_onroad, eligible && ignition_local && heartbeat, cp, health, evt.getLogMonoTime());
  auto ps = pss[0];
  fill_panda_state(ps, panda->hw_type, health);
  ps.setWrxCommandState(status);
  if (wrx_board && status != WrxCommandRouter::State::READY) {
    ps.setControlsAllowed(false);
    ps.setControlsAllowedLateral(false);
    ps.setControlsAllowedLongitudinal(false);
  }
  // A passive WRX can still be fingerprinting in ELM327. Wait for
  // confirmed NO_OUTPUT before spending the observer's single attempt.
  const bool no_output = health.safety_mode_pkt == (uint8_t)cereal::CarParams::SafetyModel::NO_OUTPUT && health.safety_param_pkt == 0;
  probe.configure(is_onroad, probe_eligible && ignition_local && !spoofing_started && no_output, health);
  probe.publish(ps);

  auto cs = std::array{ps.initCanState0(), ps.initCanState1(), ps.initCanState2()};
  for (uint32_t j = 0; j < PANDA_CAN_CNT; j++) {
    fill_panda_can_state(cs[j], can_health[j]);
  }

  // Convert faults bitset to capnp list
  // bits above the last fault type would leave unset entries, which read as relayMalfunction
  std::bitset<sizeof(health.faults_pkt) * 8> fault_bits(health.faults_pkt & ((2U << size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY)) - 1U));
  auto faults = ps.initFaults(fault_bits.count());

  size_t j = 0;
  for (size_t f = size_t(cereal::PandaState::FaultType::RELAY_MALFUNCTION);
       f <= size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY); f++) {
    if (fault_bits.test(f)) {
      faults.set(j, cereal::PandaState::FaultType(f));
      j++;
    }
  }

  if (!publish_complete(*pm, "pandaStates", msg)) commands.stop();
  if (!wrx_board) panda->send_heartbeat(engaged, engaged_mads);
  return ignition_local;
}

void send_peripheral_state(Panda *panda, PubMaster *pm, WrxCommandRouter &commands) {
  auto health_opt = panda->get_state();
  if (!health_opt) {
    // This reads the same board health as the 10 Hz check. Retire an
    // open command session on the first observed failure of either read.
    commands.stop();
    return;
  }

  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();

  auto ps = evt.initPeripheralState();
  ps.setPandaType(panda->hw_type);

  health_t health = *health_opt;
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);

  uint16_t fan_speed_rpm = panda->get_fan_speed();
  ps.setFanSpeedRpm(fan_speed_rpm);

  pm->send("peripheralState", msg);
}

std::optional<bool> process_panda_state(Panda *panda, PubMaster *pm, bool engaged, bool engaged_mads, bool is_onroad, bool spoofing_started,
                                        bool always_offroad, WrxProbe &probe, bool probe_eligible, WrxCommandRouter &commands,
                                        cereal::CarParams::Reader cp, bool eligible) {
  auto ignition_opt = send_panda_states(pm, panda, is_onroad, spoofing_started, always_offroad, probe, probe_eligible,
                                        commands, cp, eligible, engaged, engaged_mads);
  if (!ignition_opt) {
    probe.stop(true);
    commands.stop();
    LOGE("Failed to get ignition_opt");
  }
  return ignition_opt;
}

void process_peripheral_state(Panda *panda, PubMaster *pm, bool no_fan_control, bool is_onroad) {
  static Params params;
  static SubMaster sm({"deviceState", "cabinCameraState"});

  static uint64_t last_cabin_camera_t = 0;
  static uint16_t prev_fan_speed = 999;
  static int ir_pwr = 0;
  static int prev_ir_pwr = 999;
  static uint32_t prev_frame_id = UINT32_MAX;
  static bool driver_view = false;
  static bool not_car = false;
  static bool not_car_checked = false;

  // TODO: can we merge these?
  static FirstOrderFilter integ_lines_filter(0, 30.0, 0.05);
  static FirstOrderFilter integ_lines_filter_driver_view(0, 5.0, 0.05);

  {
    sm.update(0);
    if (sm.updated("deviceState") && !no_fan_control) {
      // Fan speed
      uint16_t fan_speed = sm["deviceState"].getDeviceState().getFanSpeedPercentDesired();
      if (fan_speed != prev_fan_speed || sm.frame % 100 == 0) {
        panda->set_fan_speed(fan_speed);
        prev_fan_speed = fan_speed;
      }
    }

    if (sm.updated("cabinCameraState")) {
      auto event = sm["cabinCameraState"];
      int cur_integ_lines = event.getCabinCameraState().getIntegLines();

      // reset the filter when camerad restarts
      if (event.getCabinCameraState().getFrameId() < prev_frame_id) {
        integ_lines_filter.reset(0);
        integ_lines_filter_driver_view.reset(0);
        driver_view = params.getBool("IsDriverViewEnabled");
      }
      prev_frame_id = event.getCabinCameraState().getFrameId();

      cur_integ_lines = (driver_view ? integ_lines_filter_driver_view : integ_lines_filter).update(cur_integ_lines);
      last_cabin_camera_t = event.getLogMonoTime();

      if (cur_integ_lines <= CUTOFF_IL) {
        ir_pwr = 0;
      } else if (cur_integ_lines > SATURATE_IL) {
        ir_pwr = 100;
      } else {
        ir_pwr = 100 * (cur_integ_lines - CUTOFF_IL) / (SATURATE_IL - CUTOFF_IL);
      }
    }

    // Disable IR on input timeout or when requested offroad.
    if (nanos_since_boot() - last_cabin_camera_t > 1e9 || (!is_onroad && params.getBool("DisableDriverCameraIR"))) {
      ir_pwr = 0;
    }

    // turn off IR leds if body
    if (!not_car_checked && is_onroad) {
      std::string cp_bytes = params.get("CarParams");
      if (cp_bytes.size() > 0) {
        AlignedBuffer aligned_buf;
        capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
        cereal::CarParams::Reader CP = cmsg.getRoot<cereal::CarParams>();
        not_car = CP.getNotCar();
        not_car_checked = true;
      }
    }
    if (not_car) {
      ir_pwr = 0;
    }

    if (ir_pwr != prev_ir_pwr || sm.frame % 100 == 0) {
      int16_t ir_panda = util::map_val(ir_pwr, 0, 100, 0, MAX_IR_PANDA_VAL);
      panda->set_ir_pwr(ir_panda);
      Hardware::set_ir_power(ir_pwr);
      prev_ir_pwr = ir_pwr;
    }
  }
}

void pandad_run(Panda *panda) {
  const bool no_fan_control = getenv("NO_FAN_CONTROL") != nullptr;
  const bool spoofing_started = getenv("STARTED") != nullptr;
  const bool fake_send = getenv("FAKESEND") != nullptr;

  const bool wrx_hardware = panda->firmware_matched && panda->hw_type == cereal::PandaState::PandaType::CUATRO &&
                            !fake_send && !spoofing_started && !getenv("REPLAY") && !getenv("BOARDD_LOOPBACK") &&
                            !getenv("PANDAD_MAXOUT") && !getenv("BOARDD_SKIP_FW_CHECK");
  WrxCommandRouter commands([panda](wrx_cmd_wire_t req, wrx_cmd_wire_t &reply, uint64_t expires) {
    return panda->wrx_command(req, reply, expires);
  });
  // Start helper thread for event-driven sendcan.
  std::thread send_thread(can_send_thread, panda, fake_send, std::ref(commands));

  RateKeeper rk("pandad", 100);
  WrxCanSchedule schedule;
  SubMaster sm({"selfdriveState", "deviceState", "selfdriveStateSP", "carParams"});
  PubMaster pm({"can", "pandaStates", "peripheralState"});
  PandaSafety panda_safety(panda);
  bool engaged = false;
  bool engaged_mads = false;
  bool is_onroad = false;
  bool always_offroad = false;
  WrxProbe probe([panda](wrx_obs_wire_t req, wrx_obs_wire_t &reply) { return panda->observe(req, reply); });
  std::thread observation_thread;
  std::atomic<bool> observation_done{false};
  auto observe_shadow = [&probe, &observation_done]() {
    try {
      util::set_thread_name("wrx_observe");
      SubMaster shadow({"carStateSP"});
      while (!do_exit && probe.active()) {
        shadow.update(10);
        // carParams remains alive for minutes if card stops, including
        // when the observer never received its first shadow row.
        probe.check_shadow(nanos_since_boot());
        if (shadow.updated("carStateSP")) {
          probe.observe(shadow["carStateSP"]);
        }
      }
    } catch (const std::exception &e) {
      probe.stop(true);
      LOGE("WRX observation stopped: %s", e.what());
    }
    observation_done = true;
  };
  bool passive_wrx = false;
  bool wrx_params_seen = false;
  bool command_eligible = false;
  std::string debug_tail;

  // Main loop: receive CAN first, then process lower priority panda and peripheral state.
  while (!do_exit) {
    const uint64_t read_start = nanos_since_boot();
    const bool debug_slot = can_recv(panda, &pm, probe, commands, &schedule, read_start);

    // Process peripheral state at 20 Hz
    if (rk.frame() % 5 == 0) {
      process_peripheral_state(panda, &pm, no_fan_control, is_onroad);
    }

    // Process panda state at 10 Hz
    if (rk.frame() % 10 == 0) {
      sm.update(0);
      const bool was_onroad = is_onroad;
      engaged = sm.allAliveAndValid({"selfdriveState"}) && sm["selfdriveState"].getSelfdriveState().getEnabled();
      if (sm.updated("deviceState")) {
        is_onroad = sm["deviceState"].getDeviceState().getStarted();
      }
      engaged_mads = process_mads_heartbeat(&sm);
      always_offroad = panda_safety.getOffroadMode();
      if (!is_onroad) {
        passive_wrx = false;
        wrx_params_seen = false;
      } else if (sm.updated("carParams")) {
        // A cached CarParams can still be alive across a short ignition cycle.
        wrx_params_seen = sm.valid("carParams") && sm["carParams"].isCarParams();
        passive_wrx = wrx_params_seen && WrxProbe::profile(sm["carParams"].getCarParams());
      }
      // PandaSafety initializes multiplexing on the first onroad tick.
      // A session opened immediately before that change would be reset.
      const bool probe_eligible = was_onroad && passive_wrx && panda->firmware_matched && panda->hw_type == cereal::PandaState::PandaType::CUATRO &&
                                  sm.allAliveAndValid({"deviceState", "carParams"}) && !engaged && !engaged_mads && !fake_send;
      const bool wrx_device = wrx_hardware && !always_offroad && sm.allAliveAndValid({"deviceState"}) && sm["deviceState"].isDeviceState();
      const uint64_t started_ns = wrx_device ? sm["deviceState"].getDeviceState().getStartedMonoTime() : 0;
      const bool command_device = wrx_device && wrx_params_seen && sm.allAliveAndValid({"carParams"});
      const auto cp = command_device ? sm["carParams"].getCarParams() : cereal::CarParams::Reader{};
      command_eligible = was_onroad && is_onroad && panda_safety.wrxConfigured(cp, started_ns);
      auto ignition = process_panda_state(panda, &pm, engaged, engaged_mads, is_onroad, spoofing_started, always_offroad,
                                          probe, probe_eligible, commands, cp, command_eligible);
      panda_safety.configureSafetyMode(is_onroad, cp, started_ns, wrx_device ? ignition : std::nullopt);
      // Do not hold up CAN receive for a worker still polling its socket.
      if (observation_done && observation_thread.joinable()) observation_thread.join();
      if (probe.active() && !observation_thread.joinable()) {
        observation_done = false;
        try {
          observation_thread = std::thread(observe_shadow);
        } catch (const std::system_error &e) {
          probe.stop(true);
          LOGE("WRX observation unavailable: %s", e.what());
        }
      }
    }

    // Send out peripheralState at 2Hz
    if (rk.frame() % 50 == 0) {
      send_peripheral_state(panda, &pm, commands);
    }

    // On the matched WRX the tick between camera batches carries the
    // steering exchange. Keep debug SPI off that tick. On the camera
    // tick read at most one chunk, without resubmission or a drain loop.
    // A faulted session no longer produces tagged cameras. Allow a
    // bounded diagnostic on the health tick after the fault as well.
    if (!command_eligible || debug_slot || (rk.frame() % 10 == 0 && commands.state() == WrxCommandRouter::State::FAULT)) {
      const std::string log = panda->serial_read(0, command_eligible);
      if (!log.empty()) {
        // A register fault marker may cross the 64-byte chunk boundary.
        constexpr char marker[] = "Register 0x";
        const auto joined = debug_tail + log;
        if (joined.find(marker) != std::string::npos) {
          LOGE("%s", joined.c_str());
        } else {
          LOGD("%s", log.c_str());
        }
        debug_tail = command_eligible && log.size() == USBPACKET_MAX_SIZE ? log.substr(log.size() - (sizeof(marker) - 2)) : "";
      } else {
        debug_tail.clear();
      }
    }

    // Keep every CAN, peripheral and health update on the same frame.
    // Only a calibrated, matched WRX session replaces the integer-ms
    // sleep. Neither a timestamp nor a safety deadline is adjusted.
    uint64_t next = commands.poll_deadline(schedule, read_start);
    if (!next && passive_wrx) next = probe.poll_deadline(read_start);
    if (next) {
      rk.monitorTime();
      const auto now = nanos_since_boot();
      if (now < next) std::this_thread::sleep_for(std::chrono::nanoseconds(next - now));
    } else {
      rk.keepTime();
    }
  }

  commands.stop();
  probe.stop();
  if (observation_thread.joinable()) observation_thread.join();

  // Close relay on exit to prevent a fault
  if (is_onroad && !engaged) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  send_thread.join();
}

void pandad_main_thread(std::string serial) {
  if (serial.empty()) {
    auto serials = Panda::list();

    if (serials.empty()) {
      LOGW("no pandas found, exiting");
      return;
    }
    serial = serials[0];
  }

  LOGW("connecting to panda: %s", serial.c_str());

  Panda *panda = nullptr;
  while (!do_exit) {
    panda = connect(serial);
    if (panda) break;
    util::sleep_for(100);
  }

  if (!do_exit) {
    LOGW("connected to panda");
    pandad_run(panda);
  }

  delete panda;
}
