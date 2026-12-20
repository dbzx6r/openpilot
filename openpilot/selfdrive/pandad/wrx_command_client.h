#pragma once

#include <algorithm>
#include <array>
#include <functional>
#include <mutex>
#include <sys/random.h>
#include <utility>

#include "common/timing.h"
#include "selfdrive/pandad/panda.h"

// Private command session. A successful stage acknowledges receipt only.
// The next camera slot belongs to the board.
class WrxCommandClient {
public:
  using Data = std::array<uint8_t, 8>;
  using Exchange = std::function<bool(wrx_cmd_wire_t, wrx_cmd_wire_t &, uint64_t)>;
  using Clock = std::function<uint64_t()>;

  explicit WrxCommandClient(PandaSpiHandle &spi) : WrxCommandClient(
    [&spi](wrx_cmd_wire_t req, wrx_cmd_wire_t &reply, uint64_t expires) { return spi.command(req, reply, expires); },
    nanos_since_boot) {}
  WrxCommandClient(Exchange exchange, Clock clock) : exchange_(std::move(exchange)), clock_(std::move(clock)) {}

  // One opening attempt per client. A lost ACK can mean the board
  // accepted the operation. Try only a distinct CLOSE with that same ID.
  bool open() {
    std::lock_guard lock(mutex_);
    if (std::exchange(attempted_, true)) return false;
    uint64_t id = 0;
    if (getrandom(&id, sizeof(id), GRND_NONBLOCK) != sizeof(id) || !id) return false;
    session_ = id;
    if (request(WRX_CMD_OPEN, WRX_CMD_OPENED, 0, {})) return true;
    close_locked();
    return false;
  }

  bool close() {
    std::lock_guard lock(mutex_);
    return close_locked();
  }

  // The router invokes this once while retiring the client, with the
  // session still exclusively owned. Never retry a proposal or reopen.
  // A missing or malformed ACK may follow a successful disarm.
  bool finish_close() {
    std::lock_guard lock(mutex_);
    if (!closing_id_) return false;
    const auto id = std::exchange(closing_id_, 0);
    // A late veto cannot extend the slot. Only this final disarm may
    // wait for the lock until the original camera cutoff. After expiry,
    // a normal short CLOSE still retires transport state on the board.
    const auto now = clock_();
    const auto cutoff = armed_until_ > now && armed_until_ - now <= PERIOD_NS / 2 ? armed_until_ : UINT64_MAX;
    return exchange_checked(WRX_CMD_CLOSE, WRX_CMD_CLOSED, id, 0, {}, cutoff);
  }

  // Bind only a single, validated bus-7 camera from Panda::unpack_can_buffer
  // to the exact CAN event publication timestamp. No read-latest API.
  bool receive(const WrxBatch &batch, uint64_t stamp, bool valid, uint64_t *selected = nullptr, uint64_t *skipped = nullptr) {
    std::lock_guard lock(mutex_);
    if (selected) *selected = 0;
    if (skipped) *skipped = 0;
    if (!session_) return false;
    if (!valid || !stamp || stamp > clock_()) {
      close_locked();
      return false;
    }
    if (skipped_origin_) return false;
    if (!batch.cameras) return !batch.skipped_serial && !batch.skipped_us && !batch.selected_serial;
    const bool eligible = batch.cameras == 1 && batch.session == session_ && batch.serial > serial_ &&
                          batch.serial != UINT64_MAX && stamp > last_stamp_;
    // Neither an early publication nor a missing selection receipt
    // proves the slot was short. Require Panda's independent verdict.
    if (batch.skipped_serial || batch.skipped_us) {
      if (!skipped || !eligible || !staged_ || confirmed_ || batch.selected_serial ||
          batch.skipped_serial != serial_ || batch.serial != serial_ + 1 ||
          batch.skipped_us < 18000U || batch.skipped_us >= 19000U ||
          stamp < batch_stamp_ + 18000000U || stamp <= decision_ || clock_() >= armed_until_) return false;
      // Keep the original deadline. Until card acknowledges this exact
      // pair, the old proposal is dead and new stages are forbidden.
      *skipped = skipped_origin_ = batch_stamp_;
    } else if (staged_ && !confirmed_) {
      return false;
    }
    // A counter echo or a successful SPI exchange does not prove the
    // proposal survived the later arbitration with the factory packet.
    if (batch.selected_serial) {
      if (!eligible || !staged_ || !confirmed_ || batch.selected_serial != serial_ || batch.serial != serial_ + 1) return false;
      if (selected) *selected = batch_stamp_;
    }
    last_stamp_ = std::max(last_stamp_, stamp);
    if (batch.session == session_) serial_ = std::max(serial_, batch.serial);
    batch_stamp_ = eligible ? stamp : 0;
    staged_ = false;
    confirmed_ = false;
    if (!skipped_origin_) armed_until_ = 0;
    // A factory request is intentionally untagged and takes priority.
    // A decorated camera from another session or replay is a fault.
    return eligible || (!batch.session && !batch.serial);
  }

  bool stage(uint64_t stamp, uint64_t decision, const Data &data) {
    std::lock_guard lock(mutex_);
    if (!batch_stamp_ || staged_ || skipped_origin_) return false;
    const uint64_t bound = std::exchange(batch_stamp_, 0);
    const uint64_t now = clock_();
    if (stamp != bound || decision < stamp || decision > now || stamp > UINT64_MAX - PERIOD_NS ||
        now - stamp >= PERIOD_NS || !valid_payload(data, true)) return false;
    // Freeze at the original decision. Time in transit cannot move the
    // decision closer to the next camera or extend its lifetime.
    const uint64_t age_us = (decision - stamp) / 1000U;
    if (age_us < 10000U || age_us >= 20000U) return false;
    armed_until_ = stamp + PERIOD_NS;  // an ambiguous ACK can leave a proposal on Panda
    if (!request(static_cast<uint32_t>(age_us), WRX_CMD_ACCEPTED, serial_, data, armed_until_)) {
      close_locked();
      return false;
    }
    batch_stamp_ = stamp;
    staged_ = true;
    decision_ = decision;
    proposal_ = data;
    return true;
  }

  // A stage is inert. Only another application decision can release the
  // same bytes, once, in the final millisecond of the original slot.
  bool confirm(uint64_t stamp, uint64_t decision, uint64_t confirmation, const Data &data) {
    std::lock_guard lock(mutex_);
    const auto now = clock_();
    if (!staged_ || confirmed_ || stamp != batch_stamp_ || decision != decision_ || data != proposal_ ||
        confirmation <= decision || confirmation > now || now >= armed_until_ ||
        confirmation < armed_until_ - 1000000U) return false;
    const auto offset = static_cast<uint32_t>((confirmation - stamp) / 1000U);
    if (offset <= (decision - stamp) / 1000U) return false;
    confirmed_ = true;
    if (!request(WRX_CMD_CONFIRM_BASE + offset, WRX_CMD_CONFIRMED, serial_, data, armed_until_)) {
      close_locked();
      return false;
    }
    return true;
  }

  bool skip(uint64_t origin, uint64_t decision, uint64_t next) {
    std::lock_guard lock(mutex_);
    if (!session_ || !skipped_origin_ || skipped_origin_ != origin || decision_ != decision ||
        !next || batch_stamp_ != next || clock_() >= armed_until_) return false;
    Data previous{};
    for (size_t i = 0; i < previous.size(); ++i) previous[i] = (serial_ - 1) >> (8 * i);
    if (!request(WRX_CMD_SKIP, WRX_CMD_SKIPPED, serial_, previous, armed_until_)) {
      close_locked();
      return false;
    }
    skipped_origin_ = armed_until_ = 0;
    return true;
  }

  bool pending() {
    std::lock_guard lock(mutex_);
    return staged_ || skipped_origin_;
  }

  bool withdraw(uint64_t stamp, const Data &data) {
    std::lock_guard lock(mutex_);
    if (!staged_) return false;
    staged_ = false;
    if (stamp == std::exchange(batch_stamp_, 0) && valid_payload(data, false) && (data[1] & 15U) == (proposal_[1] & 15U) &&
        request(WRX_CMD_WITHDRAW, WRX_CMD_ACCEPTED, serial_, data)) {
      armed_until_ = 0;
      return true;
    }
    close_locked();
    return false;
  }

private:
  static constexpr uint64_t PERIOD_NS = 20000000;
  static bool valid_payload(const Data &data, bool active) {
    uint8_t sum = 0x24 + 1;
    for (size_t i = 1; i < data.size(); ++i) sum += data[i];
    if (data[0] != sum || (data[1] >> 4) != (active ? 1 : 0)) return false;
    if (active) return !data[2] && !data[3] && !data[4] && (data[7] & 0xfeU) == 0x30U;
    return std::all_of(data.begin() + 2, data.end(), [](uint8_t b) { return b == 0; });
  }

  bool request(uint32_t kind, uint32_t expected, uint64_t serial, const Data &data, uint64_t expires = UINT64_MAX) {
    return exchange_checked(kind, expected, session_, serial, data, expires);
  }

  bool exchange_checked(uint32_t kind, uint32_t expected, uint64_t id, uint64_t serial, const Data &data, uint64_t expires) {
    wrx_cmd_wire_t req = {WRX_CMD_MAGIC, kind, id, serial, {}}, reply = {};
    std::copy(data.begin(), data.end(), req.data);
    if (!exchange_(req, reply, expires) || reply.magic != WRX_CMD_MAGIC || reply.kind != expected ||
        reply.session != id || reply.serial != serial || clock_() >= expires) return false;
    for (uint8_t b : reply.data) if (b) return false;
    return true;
  }

  bool close_locked() {
    batch_stamp_ = skipped_origin_ = 0;
    staged_ = false;
    if (!session_) return false;
    const bool ok = request(WRX_CMD_CLOSE, WRX_CMD_CLOSED, 0, {});
    if (!ok) closing_id_ = session_;
    session_ = 0;
    return ok;
  }

  Exchange exchange_;
  Clock clock_;
  std::mutex mutex_;
  bool attempted_ = false, staged_ = false, confirmed_ = false;
  Data proposal_{};
  uint64_t decision_ = 0, skipped_origin_ = 0;
  uint64_t armed_until_ = 0;
  uint64_t session_ = 0, closing_id_ = 0, serial_ = 0, last_stamp_ = 0, batch_stamp_ = 0;
};
