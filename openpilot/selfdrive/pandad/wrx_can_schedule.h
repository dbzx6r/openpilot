#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

// Receive-thread only. This clock controls sleeping between CAN reads.
// It cannot timestamp a CAN event, start a proposal or change its lifetime.
class WrxCanSchedule {
public:
  // Learn only before the first grant. The H7 reports age when dequeuing
  // the original. Subtract the entire read duration to allow for the
  // unknown position of that dequeue inside the transfer.
  void observe(uint64_t session, uint64_t serial, std::optional<uint32_t> age_us, uint64_t read_ns) {
    advance_ = 0;
    if (frozen_) return;
    if (session != session_) {
      *this = {};
      session_ = session;
    }
    if (!session) return;
    if (!serial || !age_us || *age_us >= PERIOD / 1000 || read_ns >= PERIOD) {
      previous_ = 0;
      return;
    }
    const uint64_t age = *age_us * 1000ULL;
    const uint64_t margin = age > read_ns ? age - read_ns : 0;
    if (previous_ && serial > previous_ && serial - previous_ == 1) {
      // Only advance on repeat evidence of queueing. Keep a guard of
      // two exchange budgets for camera jitter and host wake variation.
      // This is a polling policy, never an authorization threshold.
      const uint64_t common = std::min(margin_, margin);
      if (common > 2 * EXCHANGE) advance_ = std::min(EXCHANGE, common - 2 * EXCHANGE);
    }
    previous_ = serial;
    margin_ = margin;
  }

  bool active() const { return next_ || advance_; }
  uint32_t advance_us() const { return static_cast<uint32_t>((PERIOD / 2 - budget_) / 1000U); }

  void freeze() {
    frozen_ = true;
    advance_ = 0;
  }

  // Zero leaves the normal ratekeeper in charge. After calibration keep
  // the adjusted phase using absolute 100 Hz slots. Do not catch up with
  // a rapid sequence of reads after a stall.
  uint64_t deadline(uint64_t start, uint64_t now) {
    if (!start || now < start || now > UINT64_MAX - PERIOD) {
      *this = {};
      return 0;
    }
    if (!next_ && !advance_) return 0;
    if (!next_ || start < next_ || start - next_ >= PERIOD) next_ = start;
    const uint64_t late = start - next_;
    next_ += PERIOD;
    // A late wake uses the slew budget first. Keep the phase through
    // scheduler jitter and bound the total advance to half a read cycle.
    const uint64_t correction = std::min({advance_, budget_, EXCHANGE - std::min(EXCHANGE, late)});
    if (next_ <= now) {
      next_ = now;
    } else if (next_ - now > correction) {
      next_ -= correction;
      budget_ -= correction;
    }
    advance_ = 0;
    return next_;
  }

private:
  static constexpr uint64_t PERIOD = 10000000ULL;
  static constexpr uint64_t EXCHANGE = 1000000ULL;
  uint64_t session_ = 0, previous_ = 0, margin_ = 0;
  uint64_t next_ = 0, advance_ = 0;
  uint64_t budget_ = PERIOD / 2;
  bool frozen_ = false;
};
