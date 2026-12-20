#pragma once

#include <algorithm>
#include <functional>
#include <mutex>
#include <optional>
#include <sys/random.h>
#include <utility>

#include "selfdrive/pandad/panda.h"

// Read-only latency observation. No reference to a CAN sender, heartbeat,
// relay, controller or safety setter. All session state stays in pandad.
class WrxProbe {
public:
  using Exchange = std::function<std::optional<bool>(wrx_obs_wire_t, wrx_obs_wire_t &)>;
  explicit WrxProbe(Exchange exchange) : exchange_(std::move(exchange)) {}

  static bool profile(cereal::CarParams::Reader cp) {
    const auto configs = cp.getSafetyConfigs();
    return cp.getCarFingerprint() == "SUBARU_WRX_2024" &&
           cp.getTransmissionType() == cereal::CarParams::TransmissionType::MANUAL &&
           cp.getPassive() && cp.getDashcamOnly() && !cp.getOpenpilotLongitudinalControl() &&
           configs.size() == 1 && configs[0].getSafetyModel() == cereal::CarParams::SafetyModel::NO_OUTPUT &&
           configs[0].getSafetyParam() == 0;
  }

  // Attempt at most one OPEN per onroad interval. A safety transition or
  // failed transfer ends observation even if an old shadow reply is in flight.
  void configure(bool onroad, bool eligible, const health_t &health) {
    std::lock_guard lock(mutex_);
    const auto mode = static_cast<cereal::CarParams::SafetyModel>(health.safety_mode_pkt);
    const bool passive = (mode == cereal::CarParams::SafetyModel::NO_OUTPUT && health.safety_param_pkt == 0) ||
                         (mode == cereal::CarParams::SafetyModel::ELM327 && health.safety_param_pkt == 1);
    if (!onroad || !eligible || !passive || health.faults_pkt || health.controls_allowed_sp_pkt ||
        (health.flags_pkt & (HEALTH_FLAG_CONTROLS_ALLOWED | HEALTH_FLAG_HEARTBEAT_LOST | HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID)) ||
        (session_ && mode != mode_)) {
      close();
      if (!onroad) attempted_ = false;
      return;
    }
    if (attempted_) return;
    attempted_ = true;
    counts_ = {};
    mode_ = mode;
    serial_ = last_camera_time_ = 0;
    uint64_t id = 0;
    if (getrandom(&id, sizeof(id), GRND_NONBLOCK) != sizeof(id) || !id) {
      ++counts_.errors;
      return;
    }
    session_ = id;
    auto reply = request(WRX_OBS_OPEN, 0);
    if (!reply || reply->kind != WRX_OBS_OPENED || reply->age_us != 0) {
      if (reply) ++counts_.errors;
      session_ = 0;
    }
  }

  bool active() {
    std::lock_guard lock(mutex_);
    return session_ != 0;
  }

  void stop(bool error = false) {
    std::lock_guard lock(mutex_);
    if (error && session_) ++counts_.errors;
    close();
  }

  void receive(const WrxBatch &batch, uint64_t stamp, bool valid) {
    std::lock_guard lock(mutex_);
    if (!session_) return;
    if (!valid || !stamp) {
      ++counts_.errors;
      close();
      return;
    }
    if (!batch.cameras) return;
    invalidate();
    counts_.cameras += batch.cameras;
    if (batch.cameras == 1 && stamp > last_camera_time_ && batch.session == session_ && batch.serial > serial_) {
      ++counts_.tagged;
      batch_time_ = stamp;
    }
    // Do not reinterpret an ambiguous batch as a new observation on replay.
    last_camera_time_ = std::max(last_camera_time_, stamp);
    if (batch.session == session_) serial_ = std::max(serial_, batch.serial);
  }

  void observe(cereal::Event::Reader event) {
    std::lock_guard lock(mutex_);
    if (!session_) return;
    if (!event.getValid() || !event.isCarStateSP() || !event.getCarStateSP().hasWrxShadow()) {
      invalidate();
      return;
    }
    const auto shadow = event.getCarStateSP().getWrxShadow();
    const uint64_t stamp = shadow.getProbeBatchTime();
    if (!stamp) return;  // the first tick deliberately issues no request
    if (shadow.getVersion() != 3 || stamp != batch_time_) {
      ++counts_.unmatched;
      return;
    }
    // Use the clock sampled at observation, not SPI submission. Bound
    // the full-width difference before narrowing it to the wire type.
    const uint64_t observed = shadow.getObservedBootTime();
    const uint64_t age_us = observed >= stamp ? (observed - stamp) / 1000U : 0U;
    if (age_us < 10000U || age_us >= 20000U) {
      invalidate();
      return;
    }
    batch_time_ = 0;  // consume before attempting SPI, including busy/error
    auto reply = request(WRX_OBS_TIMED_CHECK, serial_, static_cast<uint32_t>(age_us));
    if (!reply) {
      if (!busy_) close();
      return;
    }
    if (reply->kind == WRX_OBS_FRESH && reply->age_us >= age_us && reply->age_us < 20000U) {
      ++counts_.fresh;
      counts_.min_age = counts_.min_age ? std::min(counts_.min_age, reply->age_us) : reply->age_us;
      counts_.max_age = std::max(counts_.max_age, reply->age_us);
    } else if (reply->kind == WRX_OBS_EXPIRED) {
      ++counts_.expired;
    } else if (reply->kind == WRX_OBS_REJECTED) {
      ++counts_.rejected;
    } else {
      ++counts_.errors;
      close();
      return;
    }
    ++counts_.checks;
    counts_.last_age = reply->age_us;
    // Slot status describes the previous observation, independently
    // of this check's outcome. The final slot may have no later reply.
    if (reply->reserved == WRX_OBS_SLOT_IN_TIME) ++counts_.slot_in_time;
    if (reply->reserved == WRX_OBS_SLOT_EXPIRED) ++counts_.slot_expired;
    if (reply->reserved == WRX_OBS_SLOT_INVALID) ++counts_.slot_invalid;
  }

  void publish(cereal::PandaState::Builder ps) {
    std::lock_guard lock(mutex_);
    if (!attempted_) return;
    auto out = ps.initWrxObservation();
    out.setActive(session_ != 0);
    out.setCameras(counts_.cameras);
    out.setTagged(counts_.tagged);
    out.setChecks(counts_.checks);
    out.setFresh(counts_.fresh);
    out.setExpired(counts_.expired);
    out.setRejected(counts_.rejected);
    out.setMissed(counts_.missed);
    out.setUnmatched(counts_.unmatched);
    out.setBusy(counts_.busy);
    out.setErrors(counts_.errors);
    out.setLastAgeUs(counts_.last_age);
    out.setMinFreshAgeUs(counts_.min_age);
    out.setMaxFreshAgeUs(counts_.max_age);
    out.setSlotInTime(counts_.slot_in_time);
    out.setSlotExpired(counts_.slot_expired);
    out.setSlotInvalid(counts_.slot_invalid);
  }

private:
  void invalidate() {
    if (batch_time_) ++counts_.missed;
    batch_time_ = 0;
  }

  void close() {
    invalidate();
    if (session_) {
      auto reply = request(WRX_OBS_CLOSE, 0);
      if (reply && (reply->kind != WRX_OBS_CLOSED || reply->age_us)) ++counts_.errors;
      session_ = 0;
    }
  }

  std::optional<wrx_obs_wire_t> request(uint32_t kind, uint64_t serial, uint32_t age_us = 0) {
    wrx_obs_wire_t reply = {};
    auto ok = exchange_({WRX_OBS_MAGIC, kind, session_, serial, age_us, 0}, reply);
    const uint32_t max_slot = kind == WRX_OBS_TIMED_CHECK ? WRX_OBS_SLOT_INVALID : WRX_OBS_SLOT_NONE;
    busy_ = !ok.has_value();
    if (busy_) {
      ++counts_.busy;
    } else if (!*ok || reply.magic != WRX_OBS_MAGIC || reply.session != session_ || reply.serial != serial || reply.reserved > max_slot) {
      ++counts_.errors;
    } else {
      return reply;
    }
    return std::nullopt;
  }

  Exchange exchange_;
  std::mutex mutex_;
  cereal::CarParams::SafetyModel mode_ = cereal::CarParams::SafetyModel::NO_OUTPUT;
  bool attempted_ = false, busy_ = false;
  uint64_t session_ = 0, serial_ = 0, batch_time_ = 0, last_camera_time_ = 0;
  struct {
    uint32_t cameras, tagged, checks, fresh, expired, rejected, missed, unmatched, busy, errors;
    uint32_t last_age, min_age, max_age;
    uint32_t slot_in_time, slot_expired, slot_invalid;
  } counts_ = {};
};
