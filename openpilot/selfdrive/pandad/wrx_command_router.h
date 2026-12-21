#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "selfdrive/pandad/wrx_can_schedule.h"
#include "selfdrive/pandad/wrx_command_client.h"

// Serializes the 100 Hz receive loop, the health monitor and the sendcan
// thread. Only the board can grant lateral control or select a command.
class WrxCommandRouter {
public:
  using State = cereal::PandaState::WrxCommandState;
  using CP = cereal::CarParams;
  using Exchange = WrxCommandClient::Exchange;
  using Clock = WrxCommandClient::Clock;
  static constexpr uint16_t WRX_PARAM = 25;  // Gen2 | WRX angle | checked candidate

  explicit WrxCommandRouter(Exchange exchange, Clock clock = nanos_since_boot)
      : exchange_(std::move(exchange)), clock_(std::move(clock)) {}

  // A parked MADS confirmation uses the original decimal start time.
  // A conventional start cannot authorize independent lateral control.
  static bool session_matches(const std::string &session, uint64_t start, uint16_t ae) {
    return start && session == (ae == 0 ? "acc:" : "") + std::to_string(start);
  }

  static bool profile(CP::Reader cp) {
    const auto configs = cp.getSafetyConfigs();
    const auto ae = cp.getAlternativeExperience();
    return cp.getCarFingerprint() == "SUBARU_WRX_2024" &&
           cp.getTransmissionType() == CP::TransmissionType::MANUAL &&
           cp.getSteerControlType() == CP::SteerControlType::ANGLE && !cp.getOpenpilotLongitudinalControl() &&
           !cp.getPassive() && !cp.getDashcamOnly() && configs.size() == 1 &&
           configs[0].getSafetyModel() == CP::SafetyModel::SUBARU && configs[0].getSafetyParam() == WRX_PARAM &&
           (ae == 0 || ae == 1024 || ae == 3072 || ae == 5120);
  }

  // CarParamsSP is read together with the exact CarParams used for
  // board setup. Require BSD reverse sensing when the vehicle has it.
  static uint16_t safety_param_sp(CP::Reader cp) {
    constexpr uint64_t HAS_BSM = 128;  // SubaruFlags.HAS_BSM
    return (cp.getFlags() & HAS_BSM) ? 6 : 2;
  }

  static bool matches(CP::Reader published, CP::Reader stored, uint16_t sp) {
    return profile(published) && profile(stored) && published.getFlags() == stored.getFlags() &&
           published.getAlternativeExperience() == stored.getAlternativeExperience() && safety_param_sp(stored) == sp;
  }

  static bool board_profile(const health_t &h) {
    return h.safety_mode_pkt == static_cast<uint8_t>(CP::SafetyModel::SUBARU) && h.safety_param_pkt == WRX_PARAM;
  }

  State configure(bool onroad, bool eligible, CP::Reader cp, const health_t &h) {
    return configure(onroad, eligible, cp, h, clock_());
  }

  State configure(bool onroad, bool eligible, CP::Reader cp, const health_t &h, uint64_t sampled) {
    std::lock_guard lock(mutex_);
    if (!onroad) {
      close_locked(State::UNAVAILABLE);
      return state_;
    }
    if (state_ == State::FAULT) return state_;

    const bool base = h.flags_pkt & HEALTH_FLAG_CONTROLS_ALLOWED;
    // Only MADS can hold lateral permission without a base grant.
    const bool coherent = base ? h.controls_allowed_sp_pkt == 3 :
                          h.controls_allowed_sp_pkt == 0 || (cp.getAlternativeExperience() && h.controls_allowed_sp_pkt == 1);
    const auto now = clock_();
    if (!eligible || !profile(cp) || !board_profile(h) || h.alternative_experience_pkt != cp.getAlternativeExperience() ||
        !(h.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) ||
        (h.flags_pkt & (HEALTH_FLAG_POWER_SAVE_ENABLED | HEALTH_FLAG_HEARTBEAT_DISABLED | HEALTH_FLAG_HEARTBEAT_LOST |
                        HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID | HEALTH_FLAG_NMI_RESET | HEALTH_FLAG_HARDFAULT_RESET)) ||
        h.faults_pkt || h.fault_status_pkt || !coherent || !fresh(sampled, now) ||
        (h.car_harness_status_pkt != 1 && h.car_harness_status_pkt != 2)) {
      if (client_) close_locked(State::FAULT);
      return state_;
    }

    if (!client_) {
      // The handshake resets board grants. Never inherit a pre-OPEN vote.
      if (h.controls_allowed_sp_pkt) return state_;
      client_ = std::make_unique<WrxCommandClient>(exchange_, clock_);
      if (!client_->open()) {
        close_locked(State::FAULT);
        return state_;
      }
      state_ = State::READY;
    } else if (sampled <= health_ns_ || !fresh(health_ns_, now) || h.uptime_pkt < last_.uptime_pkt ||
               h.car_harness_status_pkt != last_.car_harness_status_pkt ||
               h.alternative_experience_pkt != last_.alternative_experience_pkt ||
               h.safety_tx_blocked_pkt != last_.safety_tx_blocked_pkt || h.safety_rx_invalid_pkt != last_.safety_rx_invalid_pkt ||
               h.tx_buffer_overflow_pkt != last_.tx_buffer_overflow_pkt || h.rx_buffer_overflow_pkt != last_.rx_buffer_overflow_pkt ||
               h.spi_error_count_pkt != last_.spi_error_count_pkt) {
      close_locked(State::FAULT);
      return state_;
    }
    last_ = h;
    // Do not credit the time spent on health, heartbeat or OPEN transfers.
    health_ns_ = sampled;
    if (!fresh(health_ns_, clock_())) close_locked(State::FAULT);
    return state_;
  }

  uint64_t receive(const WrxBatch &batch, uint64_t stamp, bool valid, uint64_t *skipped = nullptr,
                   WrxCanSchedule *schedule = nullptr, uint64_t read_start = 0) {
    std::lock_guard lock(mutex_);
    if (skipped) *skipped = 0;
    uint64_t selected = 0;
    if (client_ && (!fresh(health_ns_, clock_()) || !client_->receive(batch, stamp, valid, &selected, skipped))) {
      close_locked(State::FAULT);
    }
    if (schedule) {
      if (!client_) {
        *schedule = {};
      } else if (last_.controls_allowed_sp_pkt || selected || client_->pending()) {
        schedule->freeze();
      } else if (batch.cameras == 1 && batch.session && read_start && read_start < stamp) {
        // The client checked session, serial and publication order above.
        // An ordinary receipt interrupts calibration without supplying an age.
        schedule->observe(batch.session, batch.serial, batch.camera_age_us, stamp - read_start);
      }
    }
    return client_ ? selected : 0;
  }

  // The 10 Hz health poll can report a grant or close the session
  // after receive() in this same iteration. Recheck before spending a
  // pending adjustment. Never block CAN on a simultaneous host exchange.
  uint64_t poll_deadline(WrxCanSchedule &schedule, uint64_t start) {
    if (!schedule.active()) return 0;
    std::unique_lock lock(mutex_, std::try_to_lock);
    const auto now = clock_();
    if (!lock.owns_lock()) {
      schedule.freeze();
    } else if (!client_ || !fresh(health_ns_, now)) {
      schedule = {};
      return 0;
    } else if (last_.controls_allowed_sp_pkt || client_->pending()) {
      schedule.freeze();
    }
    return schedule.deadline(start, now);
  }

  // True consumes the entire event. Private metadata is never forwarded
  // through bulk CAN, even for an unconfigured or failed session.
  bool consume(cereal::Event::Reader event, WrxStageReceipt *out = nullptr) {
    if (out) *out = {};
    std::lock_guard lock(mutex_);
    const bool command = event.hasWrxCommand();
    if (!event.isSendcan() || (event.getSendcan().size() && (command || client_))) {
      if (client_) close_locked(State::FAULT);
      return true;
    }
    if (!command) {
      if (client_ && !event.getValid() && client_->pending()) close_locked(State::FAULT);
      return state_ != State::UNAVAILABLE;
    }
    if (!client_) return true;

    const auto req = event.getWrxCommand();
    const auto payload = req.getData();
    const auto camera = req.getCameraMonoTime();
    const auto decision = req.getDecisionMonoTime();
    const auto confirmation = req.getConfirmMonoTime();
    const auto skip = req.getSkipMonoTime();
    const auto commit = req.getCommitMonoTime();
    const auto receipt_end = req.getReceiptEndNs();
    const auto now = clock_();
    WrxCommandClient::Data data{};
    if (!camera || camera > decision || decision > event.getLogMonoTime() || confirmation > event.getLogMonoTime() ||
        commit > event.getLogMonoTime() || (commit && !confirmation) || (bool(confirmation) != bool(receipt_end)) ||
        event.getLogMonoTime() > now || !fresh(health_ns_, now)) {
      close_locked(State::FAULT);
      return true;
    }
    const bool allowed = state_ == State::READY && event.getValid() && (last_.controls_allowed_sp_pkt & 1U);
    if (skip) {
      if (!allowed || confirmation || payload.size() || skip > event.getLogMonoTime() || !client_->skip(camera, decision, skip)) {
        close_locked(State::FAULT);
      }
      return true;
    }
    if (payload.size() != data.size()) {
      close_locked(State::FAULT);
      return true;
    }
    std::copy(payload.begin(), payload.end(), data.begin());
    // An invalid car state can be the reason a withdrawal is necessary.
    // Positive commands require the most recent affirmative board report.
    const bool request = data[1] & 0x10U;
    bool ok = false;
    if (!request) {
      ok = !confirmation && client_->withdraw(camera, data);
    } else if (allowed) {
      if (commit) {
        ok = client_->commit(camera, decision, confirmation, commit, receipt_end, data);
      } else if (confirmation) {
        ok = client_->confirm(camera, decision, confirmation, receipt_end, data, out);
      } else {
        ok = client_->stage(camera, decision, data, out);
      }
    }
    if (!ok) close_locked(State::FAULT);
    return true;
  }

  // Production send thread only. Publish after releasing the router lock.
  // A successful local send is never a vote or proof of receipt by card.
  template <class Publish>
  bool consume_and_publish(cereal::Event::Reader event, Publish publish) {
    WrxStageReceipt receipt;
    if (!consume(event, &receipt)) return false;
    if (receipt.end_ns && (state() != State::READY || !receipt.current(clock_()) ||
                           !publish(receipt) || !receipt.current(clock_()))) stop();
    return true;
  }

  State state() const {
    std::lock_guard lock(mutex_);
    return state_;
  }

  void stop() {
    std::lock_guard lock(mutex_);
    if (client_) close_locked(State::FAULT);
  }

private:
  static bool fresh(uint64_t stamp, uint64_t now) {
    // Same 150 ms maximum report age as the WRX application.
    return stamp && now >= stamp && now - stamp <= 150000000ULL;
  }

  void close_locked(State next) {
    if (client_) {
      // A failed withdrawal may already have attempted CLOSE. Only an
      // unconfirmed CLOSE is eligible for one final disarm-only exchange.
      if (!client_->close()) client_->finish_close();
      client_.reset();
    }
    health_ns_ = 0;
    state_ = next;
  }

  mutable std::mutex mutex_;
  Exchange exchange_;
  Clock clock_;
  std::unique_ptr<WrxCommandClient> client_;
  health_t last_{};
  uint64_t health_ns_ = 0;
  State state_ = State::UNAVAILABLE;
};
