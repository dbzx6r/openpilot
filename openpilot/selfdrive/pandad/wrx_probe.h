#pragma once

#include <algorithm>
#include <functional>
#include <mutex>
#include <optional>
#include <sys/random.h>
#include <utility>

#include "common/swaglog.h"
#include "common/timing.h"
#include "selfdrive/pandad/panda.h"
#include "selfdrive/pandad/wrx_can_schedule.h"

// Read-only latency observation. No reference to a CAN sender, heartbeat,
// relay, controller or safety setter. All session state stays in pandad.
class WrxProbe {
public:
  using Exchange = std::function<std::optional<bool>(wrx_obs_wire_t, wrx_obs_wire_t &)>;
  using Clock = std::function<uint64_t()>;
  explicit WrxProbe(Exchange exchange, Clock clock = nanos_since_boot)
      : exchange_(std::move(exchange)), clock_(std::move(clock)) {}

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
    // Retry a skipped or failed CLOSE only at the health
    // cadence. A change of safety mode already reset the board observer.
    if (closing_id_ && (!passive || mode != mode_)) closing_id_ = 0;
    const bool board_reset = session_ && (health.uptime_pkt < uptime_ || health.car_harness_status_pkt != harness_);
    uptime_ = health.uptime_pkt;
    harness_ = health.car_harness_status_pkt;
    if (closing_id_ || !onroad || !eligible || !passive || health.faults_pkt || health.fault_status_pkt || health.controls_allowed_sp_pkt ||
        (health.flags_pkt & (HEALTH_FLAG_CONTROLS_ALLOWED | HEALTH_FLAG_HEARTBEAT_LOST | HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID |
                             HEALTH_FLAG_HEARTBEAT_DISABLED | HEALTH_FLAG_NMI_RESET | HEALTH_FLAG_HARDFAULT_RESET)) ||
        (session_ && mode != mode_) || board_reset) {
      close();
      if (!onroad) attempted_ = false;
      return;
    }
    if (attempted_) return;
    attempted_ = true;
    counts_ = {};
    slot_pending_ = delayed_slot_ = false;
    schedule_ = {};
    mode_ = mode;
    serial_ = last_camera_time_ = 0;
    uint64_t id = 0;
    if (getrandom(&id, sizeof(id), GRND_NONBLOCK) != sizeof(id) || !id) {
      record_error("session ID unavailable");
      return;
    }
    session_ = id;
    shadow_time_ = nanos_since_boot();
    // Only the matched no-output observer opts in to H7 dequeue ages.
    auto reply = request(mode == cereal::CarParams::SafetyModel::NO_OUTPUT ? WRX_OBS_OPEN_TIMING : WRX_OBS_OPEN, 0);
    if (!reply || reply->kind != WRX_OBS_OPENED || reply->age_us != 0) {
      if (reply) record_error("unexpected OPEN reply");
      // A lost or corrupt response can follow a successful board OPEN.
      // Close with the same ID unless the request was skipped or refused.
      if (busy_ || (reply && reply->kind == WRX_OBS_REJECTED)) {
        session_ = 0;
      } else {
        close();
      }
    }
  }

  bool active() {
    std::lock_guard lock(mutex_);
    return session_ != 0;
  }

  void stop(bool error = false) {
    std::lock_guard lock(mutex_);
    if (error && session_) record_error("Panda health or observation worker unavailable");
    close();
  }

  // Only the CAN thread configures, updates and reads schedule_. If
  // the worker is exchanging a reply, keep the previously learned phase
  // instead of sleeping back to RateKeeper's original wake time. A
  // concurrent close can affect at most this sleep, never the next check.
  uint64_t poll_deadline(uint64_t start) {
    if (!schedule_.active()) return 0;
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (lock.owns_lock() && !session_) return 0;
    return schedule_.deadline(start, clock_());
  }

  void receive(const WrxBatch &batch, uint64_t stamp, bool valid, uint64_t read_start = 0) {
    std::lock_guard lock(mutex_);
    if (!session_) return;
    if (!valid || !stamp) {
      record_error("invalid CAN batch");
      close();
      return;
    }
    if (!batch.cameras) return;
    invalidate();
    counts_.cameras += batch.cameras;
    if (batch.cameras == 1 && stamp > last_camera_time_ && batch.session == session_ && batch.serial > serial_) {
      ++counts_.tagged;
      batch_time_ = stamp;
      if (mode_ == cereal::CarParams::SafetyModel::NO_OUTPUT && read_start && read_start < stamp &&
          !batch.selected_serial && !batch.skipped_serial && batch.camera_age_us && *batch.camera_age_us < 10000U) {
        schedule_.observe(session_, batch.serial, batch.camera_age_us, stamp - read_start);
        ++counts_.dequeue_samples;
        counts_.last_dequeue_age = *batch.camera_age_us;
      } else {
        schedule_.observe(session_, 0, std::nullopt, 0);
      }
    } else {
      schedule_.observe(session_, 0, std::nullopt, 0);
    }
    // Do not reinterpret an ambiguous batch as a new observation on replay.
    last_camera_time_ = std::max(last_camera_time_, stamp);
    if (batch.session == session_) serial_ = std::max(serial_, batch.serial);
  }

  void check_shadow(uint64_t now) {
    std::lock_guard lock(mutex_);
    if (session_ && now >= shadow_time_ && now - shadow_time_ >= 100000000ULL) {
      record_error("no shadow update for 100 ms");
      close();
    }
  }

  void observe(cereal::Event::Reader event, uint64_t now = nanos_since_boot()) {
    std::lock_guard lock(mutex_);
    if (!session_) return;
    if (!event.isCarStateSP() || !event.getCarStateSP().hasWrxShadow()) {
      invalidate();
      return;
    }
    const auto shadow = event.getCarStateSP().getWrxShadow();
    if (shadow.getVersion() != 3) {
      invalidate();
      return;
    }
    const uint64_t observed = shadow.getObservedBootTime();
    // card may be alive before the CAN parsers have synchronized.
    // An invalid event can demonstrate liveness but never issue a check.
    if (observed <= now && observed > shadow_time_) shadow_time_ = observed;
    if (!event.getValid()) {
      invalidate();
      return;
    }
    const uint64_t stamp = shadow.getProbeBatchTime();
    if (!stamp) return;  // the first tick deliberately issues no request
    if (stamp != batch_time_) {
      ++counts_.unmatched;
      return;
    }
    // Use the clock sampled at observation, not SPI submission. Bound
    // the full-width difference before narrowing it to the wire type.
    const uint64_t age_us = observed >= stamp ? (observed - stamp) / 1000U : 0U;
    if (observed > now || shadow.getCanMonoTime() <= stamp || shadow.getCanMonoTime() > observed ||
        shadow.getCameraBatchTime() || shadow.getCameraRequest() || shadow.getCameraSelected() ||
        age_us < 10000U || age_us >= 20000U) {
      invalidate();
      return;
    }
    batch_time_ = 0;  // consume before attempting SPI, including busy/error
    const uint64_t start = clock_();
    auto reply = request(WRX_OBS_INTERVAL_CHECK, serial_, static_cast<uint32_t>(age_us));
    const uint64_t end = clock_();
    if (!reply) {
      if (!busy_) close();
      return;
    }
    // A delayed ACK keeps the protocol synchronized, but neither the
    // check nor its eventual completion can qualify for preflight.
    const bool delayed = end < start || end - start >= 1000000ULL;
    if (delayed) ++counts_.delayed_replies;
    // A previous completion can be reported once and only after a
    // fresh check. A skipped SPI exchange leaves it outstanding.
    const uint32_t slot = reply->reserved & 0xffffU;
    const uint32_t interval = reply->reserved >> 16;
    const bool measured = slot == WRX_OBS_SLOT_IN_TIME || slot == WRX_OBS_SLOT_EXPIRED;
    // Never combine a previous completion with the current request's age.
    // A missing, out-of-order or contradictory result invalidates the session.
    if (((slot != WRX_OBS_SLOT_NONE) != slot_pending_) ||
        (measured && (interval < counts_.last_age || interval >= 40000U ||
                      ((interval <= previous_offset_us_ + 10000U) != (slot == WRX_OBS_SLOT_IN_TIME)))) ||
        (!measured && interval)) {
      record_error("inconsistent camera interval or slot");
      close();
      return;
    }
    if (reply->kind == WRX_OBS_FRESH && reply->age_us >= age_us && reply->age_us < 20000U) {
      if (delayed) {
        ++counts_.delayed_fresh;
      } else {
        ++counts_.fresh;
        const uint32_t delay = reply->age_us - static_cast<uint32_t>(age_us);
        counts_.max_receipt_delay = std::max(counts_.max_receipt_delay, delay);
        counts_.min_age = counts_.min_age ? std::min(counts_.min_age, reply->age_us) : reply->age_us;
        counts_.max_age = std::max(counts_.max_age, reply->age_us);
      }
    } else if (reply->kind == WRX_OBS_EXPIRED) {
      ++counts_.expired;
    } else if (reply->kind == WRX_OBS_REJECTED) {
      ++counts_.rejected;
    } else {
      record_error("unexpected timing result or age");
      close();
      return;
    }
    ++counts_.checks;
    slot_pending_ = reply->kind == WRX_OBS_FRESH;
    counts_.last_age = reply->age_us;
    // Slot status describes the previous observation, independently
    // of this check's outcome. The final slot may have no later reply.
    if (measured) {
      counts_.min_interval = counts_.min_interval ? std::min(counts_.min_interval, interval) : interval;
      counts_.max_interval = std::max(counts_.max_interval, interval);
      counts_.max_decision_age = std::max(counts_.max_decision_age, interval - previous_offset_us_);
    }
    if (slot == WRX_OBS_SLOT_IN_TIME && !delayed_slot_ && !delayed) ++counts_.slot_in_time;
    delayed_slot_ = delayed && slot_pending_;
    if (slot == WRX_OBS_SLOT_EXPIRED) ++counts_.slot_expired;
    if (slot == WRX_OBS_SLOT_INVALID) ++counts_.slot_invalid;
    previous_offset_us_ = static_cast<uint32_t>(age_us);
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
    out.setMinCameraIntervalUs(counts_.min_interval);
    out.setMaxCameraIntervalUs(counts_.max_interval);
    out.setMaxDecisionAgeUs(counts_.max_decision_age);
    out.setMaxReceiptDelayUs(counts_.max_receipt_delay);
    out.setDelayedReplies(counts_.delayed_replies);
    out.setDelayedFresh(counts_.delayed_fresh);
    out.setDequeueSamples(counts_.dequeue_samples);
    out.setLastDequeueAgeUs(counts_.last_dequeue_age);
    out.setPollAdvanceUs(schedule_.advance_us());
  }

private:
  void record_error(const char *reason) {
    ++counts_.errors;
    LOGE("WRX passive timing failure (%s), checks=%u fresh=%u", reason, counts_.checks, counts_.fresh);
  }

  void invalidate() {
    if (batch_time_) ++counts_.missed;
    batch_time_ = 0;
  }

  void close() {
    invalidate();
    if (session_) {
      closing_id_ = std::exchange(session_, 0);
      close_retry_ = false;
    }
    if (closing_id_) {
      auto reply = request(WRX_OBS_CLOSE, 0);
      if (reply && (reply->kind != WRX_OBS_CLOSED || reply->age_us)) record_error("unexpected CLOSE reply");
      // A lost reply leaves the board's state uncertain. Retry once with
      // the same ID, never OPEN again in this onroad interval.
      if (busy_) return;
      if (!reply && !close_retry_) close_retry_ = true;
      else closing_id_ = 0;
    }
  }

  std::optional<wrx_obs_wire_t> request(uint32_t kind, uint64_t serial, uint32_t age_us = 0) {
    wrx_obs_wire_t reply = {};
    const uint64_t id = kind == WRX_OBS_CLOSE ? closing_id_ : session_;
    auto ok = exchange_({WRX_OBS_MAGIC, kind, id, serial, age_us, 0}, reply);
    const bool invalid_detail = kind == WRX_OBS_INTERVAL_CHECK ? (reply.reserved & 0xffffU) > WRX_OBS_SLOT_INVALID
                                                               : reply.reserved != 0;
    busy_ = !ok.has_value();
    if (busy_) {
      ++counts_.busy;
    } else if (!*ok || reply.magic != WRX_OBS_MAGIC || reply.session != id || reply.serial != serial || invalid_detail) {
      record_error(*ok ? "unmatched or malformed SPI reply" : "failed SPI exchange");
    } else {
      return reply;
    }
    return std::nullopt;
  }

  Exchange exchange_;
  Clock clock_;
  WrxCanSchedule schedule_;
  bool delayed_slot_ = false;
  std::mutex mutex_;
  cereal::CarParams::SafetyModel mode_ = cereal::CarParams::SafetyModel::NO_OUTPUT;
  bool attempted_ = false, busy_ = false, slot_pending_ = false;
  bool close_retry_ = false;
  uint64_t shadow_time_ = 0;
  uint32_t uptime_ = 0, previous_offset_us_ = 0;
  uint8_t harness_ = 0;
  uint64_t session_ = 0, closing_id_ = 0, serial_ = 0, batch_time_ = 0, last_camera_time_ = 0;
  struct {
    uint32_t cameras, tagged, checks, fresh, expired, rejected, missed, unmatched, busy, errors;
    uint32_t delayed_replies, delayed_fresh, dequeue_samples, last_dequeue_age;
    uint32_t last_age, min_age, max_age;
    uint32_t slot_in_time, slot_expired, slot_invalid;
    uint32_t min_interval, max_interval, max_decision_age, max_receipt_delay;
  } counts_ = {};
};
