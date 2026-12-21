#pragma once

#include <algorithm>
#include <array>
#include <functional>
#include <mutex>
#include <sys/random.h>
#include <utility>

#include "common/timing.h"
#include "selfdrive/pandad/panda.h"

// A local timing receipt is never permission to transmit. Session and
// serial stay inside pandad. The application must name the exact exchange.
struct WrxStageReceipt {
  uint64_t camera_ns = 0, decision_ns = 0, confirm_ns = 0;
  uint64_t start_ns = 0, end_ns = 0;
  uint32_t age_us = 0;

  bool current(uint64_t now) const {
    return end_ns && end_ns <= now && now - camera_ns < 20000000U && now - decision_ns < 10000000U &&
           (!confirm_ns || now - confirm_ns < 1000000U);
  }

  void write(cereal::WrxStageReceipt::Builder out) const {
    out.setCameraMonoTime(camera_ns);
    out.setDecisionMonoTime(decision_ns);
    out.setConfirmMonoTime(confirm_ns);
    out.setSpiStartNs(start_ns);
    out.setSpiEndNs(end_ns);
    out.setAgeUs(age_us);
  }
};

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
      if (!skipped || !eligible || phase_ != Phase::STAGED || batch.selected_serial ||
          batch.skipped_serial != serial_ || batch.serial != serial_ + 1 ||
          batch.skipped_us < 18000U || batch.skipped_us >= 19000U ||
          stamp < batch_stamp_ + 18000000U || stamp <= decision_ || clock_() >= armed_until_) return false;
      // Keep the original deadline. Until card acknowledges this exact
      // pair, the old proposal is dead and new stages are forbidden.
      *skipped = skipped_origin_ = batch_stamp_;
    } else if (phase_ == Phase::STAGED || phase_ == Phase::CONFIRMED) {
      return false;
    }
    // A counter echo or a successful SPI exchange does not prove the
    // proposal survived the later arbitration with the factory packet.
    if (batch.selected_serial) {
      if (!eligible || phase_ != Phase::COMMITTED || batch.selected_serial != serial_ || batch.serial != serial_ + 1) return false;
      if (selected) *selected = batch_stamp_;
    }
    last_stamp_ = std::max(last_stamp_, stamp);
    if (batch.session == session_) serial_ = std::max(serial_, batch.serial);
    batch_stamp_ = eligible ? stamp : 0;
    clear_proposal();
    if (!skipped_origin_) armed_until_ = 0;
    // A factory request is intentionally untagged and takes priority.
    // A decorated camera from another session or replay is a fault.
    return eligible || (!batch.session && !batch.serial);
  }

  bool stage(uint64_t stamp, uint64_t decision, const Data &data, WrxStageReceipt *out = nullptr) {
    std::lock_guard lock(mutex_);
    if (out) *out = {};
    if (!batch_stamp_ || phase_ != Phase::EMPTY || skipped_origin_) return false;
    const uint64_t bound = std::exchange(batch_stamp_, 0);
    const uint64_t now = clock_();
    if (stamp != bound || decision < stamp || decision > now || stamp > UINT64_MAX - PERIOD_NS ||
        now - stamp >= PERIOD_NS || !valid_payload(data, true)) return false;
    // Freeze at the original decision. Time in transit cannot move the
    // decision closer to the next camera or extend its lifetime.
    const uint64_t age_us = (decision - stamp) / 1000U;
    if (age_us < 10000U || age_us >= 20000U) return false;
    // The K+20 ms deadline is also at most 10 ms after the decision.
    // Never shift either clock to an ACK, even if a transfer stalls.
    armed_until_ = stamp + PERIOD_NS;
    WrxStageReceipt receipt{stamp, decision};
    if (!exchange_checked(static_cast<uint32_t>(age_us), WRX_CMD_STAGED, session_, serial_, data, armed_until_, now, &receipt) ||
        receipt.age_us < age_us || receipt.age_us >= 20000U) {
      close_locked();
      return false;
    }
    batch_stamp_ = stamp;
    phase_ = Phase::STAGED;
    decision_ = decision;
    proposal_ = data;
    receipt_ = receipt;
    if (out) *out = receipt;
    return true;
  }

  // Scheduling hint only. A preliminary confirmation is still inert.
  // H7 independently checks the actual elapsed time and the original slot.
  bool confirm(uint64_t stamp, uint64_t decision, uint64_t confirmation, uint64_t receipt_end,
               const Data &data, WrxStageReceipt *out = nullptr) {
    std::lock_guard lock(mutex_);
    if (out) *out = {};
    const auto now = clock_();
    if (phase_ != Phase::STAGED || stamp != batch_stamp_ || decision != decision_ || data != proposal_ ||
        receipt_end != receipt_.end_ns || confirmation < receipt_end || confirmation > now || now >= armed_until_ ||
        (receipt_.age_us < 19000U && confirmation - receipt_end < (19000U - receipt_.age_us) * 1000U)) return false;

    // Allow strictly less than one millisecond from the application's
    // preliminary vote through the COMMIT acknowledgement. Avoid overflow.
    commit_until_ = confirmation + std::min(VOTE_NS, armed_until_ - confirmation);
    WrxStageReceipt receipt{stamp, decision, confirmation};
    if (!exchange_checked(WRX_CMD_CONFIRM_BASE + receipt_.age_us, WRX_CMD_CONFIRMED, session_, serial_, data,
                          commit_until_, now, &receipt) ||
        receipt.age_us < 19000U || receipt.age_us >= 20000U || receipt.age_us < receipt_.age_us ||
        receipt.age_us <= (decision - stamp) / 1000U) {
      close_locked();
      return false;
    }
    phase_ = Phase::CONFIRMED;
    receipt_ = receipt;
    if (out) *out = receipt;
    return true;
  }

  // No timer or receipt can commit a proposal. Require another application
  // decision strictly after the complete board confirmation was received.
  bool commit(uint64_t stamp, uint64_t decision, uint64_t confirmation, uint64_t vote, uint64_t receipt_end, const Data &data) {
    std::lock_guard lock(mutex_);
    const auto now = clock_();
    if (phase_ != Phase::CONFIRMED || stamp != batch_stamp_ || decision != decision_ || data != proposal_ ||
        confirmation != receipt_.confirm_ns || receipt_end != receipt_.end_ns || vote <= receipt_end ||
        vote > now || now >= commit_until_) return false;
    if (!exchange_checked(WRX_CMD_COMMIT_BASE + receipt_.age_us, WRX_CMD_COMMITTED, session_, serial_, data, commit_until_, now)) {
      close_locked();
      return false;
    }
    phase_ = Phase::COMMITTED;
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
    return phase_ != Phase::EMPTY || skipped_origin_;
  }

  bool withdraw(uint64_t stamp, const Data &data) {
    std::lock_guard lock(mutex_);
    if (phase_ == Phase::EMPTY) return false;
    clear_proposal();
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
  static constexpr uint64_t VOTE_NS = 1000000;
  enum class Phase { EMPTY, STAGED, CONFIRMED, COMMITTED };

  void clear_proposal() {
    phase_ = Phase::EMPTY;
    receipt_ = {};
    commit_until_ = 0;
  }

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

  bool exchange_checked(uint32_t kind, uint32_t expected, uint64_t id, uint64_t serial, const Data &data,
                        uint64_t expires, uint64_t earliest = 0, WrxStageReceipt *receipt = nullptr) {
    wrx_cmd_wire_t req = {WRX_CMD_MAGIC, kind, id, serial, {}}, reply = {};
    std::copy(data.begin(), data.end(), req.data);
    // Bracket the entire original exchange, including acquisition of the
    // SPI lock and all polls. Do not bracket a later read of cached data.
    const auto start = clock_();
    if (start < earliest || start >= expires) return false;
    const bool ok = exchange_(req, reply, expires);
    const auto end = clock_();
    if (!ok || reply.magic != WRX_CMD_MAGIC || reply.kind != expected || reply.session != id || reply.serial != serial ||
        end >= expires || (earliest && (end <= start || end - start >= VOTE_NS))) return false;
    for (size_t i = receipt ? 4 : 0; i < sizeof(reply.data); ++i) if (reply.data[i]) return false;
    if (receipt) {
      receipt->start_ns = start;
      receipt->end_ns = end;
      receipt->age_us = 0;
      for (size_t i = 0; i < 4; ++i) receipt->age_us |= static_cast<uint32_t>(reply.data[i]) << (8 * i);
    }
    return true;
  }

  bool close_locked() {
    batch_stamp_ = skipped_origin_ = 0;
    clear_proposal();
    if (!session_) return false;
    const bool ok = request(WRX_CMD_CLOSE, WRX_CMD_CLOSED, 0, {});
    if (!ok) closing_id_ = session_;
    session_ = 0;
    return ok;
  }

  Exchange exchange_;
  Clock clock_;
  std::mutex mutex_;
  bool attempted_ = false;
  Phase phase_ = Phase::EMPTY;
  WrxStageReceipt receipt_{};
  uint64_t commit_until_ = 0;
  Data proposal_{};
  uint64_t decision_ = 0, skipped_origin_ = 0;
  uint64_t armed_until_ = 0;
  uint64_t session_ = 0, closing_id_ = 0, serial_ = 0, last_stamp_ = 0, batch_stamp_ = 0;
};
