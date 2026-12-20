#include <array>
#include <climits>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/panda.h"
#include "selfdrive/pandad/wrx_probe.h"

struct PandaTest : public Panda {
  PandaTest(int can_list_size, cereal::PandaState::PandaType hw_type);
  void test_can_send();
  void test_can_recv(uint32_t chunk_size = 0);
  void test_chunked_can_recv();
  void test_wrx_receive();

  std::map<int, std::string> test_data;
  int can_list_size = 0;
  int total_pakets_size = 0;
  MessageBuilder msg;
  capnp::List<cereal::CanData>::Reader can_data_list;
};

PandaTest::PandaTest(int can_list_size_, cereal::PandaState::PandaType hw_type_) : can_list_size(can_list_size_), Panda() {
  this->hw_type = hw_type_;
  int data_limit = ((hw_type == cereal::PandaState::PandaType::RED_PANDA) ? std::size(dlc_to_len) : 8);
  // prepare test data
  for (int i = 0; i < data_limit; ++i) {
    int data_len = dlc_to_len[i];
    std::string bytes(data_len, '\0');
    for (int j = 0; j < data_len; ++j) bytes[j] = static_cast<char>((i * 31 + j) & 0xff);
    test_data[data_len] = bytes;
  }

  // generate can messages for this panda
  auto can_list = msg.initEvent().initSendcan(can_list_size);
  for (uint8_t i = 0; i < can_list_size; ++i) {
    auto can = can_list[i];
    uint32_t id = i % data_limit;
    const std::string &dat = test_data[dlc_to_len[id]];
    can.setAddress(i);
    can.setSrc(i % 3);
    can.setDat(kj::ArrayPtr((uint8_t *)dat.data(), dat.size()));
    total_pakets_size += sizeof(can_header) + dat.size();
  }

  can_data_list = can_list.asReader();
}

void PandaTest::test_can_send() {
  std::vector<uint8_t> unpacked_data;
  this->pack_can_buffer(can_data_list, [&](uint8_t *chunk, size_t size) {
    unpacked_data.insert(unpacked_data.end(), chunk, &chunk[size]);
  });
  CHECK(unpacked_data.size() == total_pakets_size);

  int cnt = 0;
  for (int pos = 0, pckt_len = 0; pos < unpacked_data.size(); pos += pckt_len) {
    can_header header;
    memcpy(&header, &unpacked_data[pos], sizeof(can_header));
    const uint8_t data_len = dlc_to_len[header.data_len_code];
    pckt_len = sizeof(can_header) + data_len;

    CHECK(header.addr == cnt);
    CHECK(test_data.find(data_len) != test_data.end());
    const std::string &dat = test_data[data_len];
    CHECK(memcmp(dat.data(), &unpacked_data[pos + sizeof(can_header)], dat.size()) == 0);
    ++cnt;
  }
  CHECK(cnt == can_list_size);
}

void PandaTest::test_can_recv(uint32_t rx_chunk_size) {
  std::vector<can_frame> frames;
  this->pack_can_buffer(can_data_list, [&](uint8_t *data, uint32_t size) {
    if (rx_chunk_size == 0) {
      CHECK(this->unpack_can_buffer(data, size, frames));
    } else {
      this->receive_buffer_size = 0;
      uint32_t pos = 0;

      while (pos < size) {
        uint32_t chunk_size = std::min(rx_chunk_size, size - pos);
        memcpy(&this->receive_buffer[this->receive_buffer_size], &data[pos], chunk_size);
        this->receive_buffer_size += chunk_size;
        pos += chunk_size;

        CHECK(this->unpack_can_buffer(this->receive_buffer, this->receive_buffer_size, frames));
      }
    }
  });

  CHECK(frames.size() == can_list_size);
  for (int i = 0; i < frames.size(); ++i) {
    CHECK(frames[i].address == i);
    CHECK(test_data.find(frames[i].dat.size()) != test_data.end());
    const std::string &dat = test_data[frames[i].dat.size()];
    CHECK(memcmp(dat.data(), frames[i].dat.data(), dat.size()) == 0);
  }
}

void PandaTest::test_wrx_receive() {
  std::array<uint8_t, sizeof(can_header) + 24> packet = {};
  const uint64_t session = 0xaabbccdd11223344ULL, serial = 0x1111111122222222ULL;
  can_header header = {};
  header.bus = 7;
  header.addr = 0x124;
  header.data_len_code = 12;
  auto *payload = packet.data() + sizeof(header);
  payload[0] = 0x26;
  payload[1] = 1;
  memcpy(payload + 8, &session, 8);
  memcpy(payload + 16, &serial, 8);
  std::vector<can_frame> frames;
  WrxBatch batch;
  auto decode = [&]() {
    header.checksum = 0;
    memcpy(packet.data(), &header, sizeof(header));
    header.checksum = calculate_checksum(packet.data(), packet.size());
    memcpy(packet.data(), &header, sizeof(header));
    uint32_t size = packet.size();
    bool ok = unpack_can_buffer(packet.data(), size, frames, &batch);
    CHECK(!size);
    return ok;
  };
  CHECK(decode());
  CHECK(batch.cameras == 1 && batch.session == session && batch.serial == serial);
  CHECK(frames.size() == 1 && frames[0].src == 2 && frames[0].address == 0x124);
  CHECK(frames[0].dat == std::string(reinterpret_cast<char *>(payload), 8));
  CHECK(decode() && batch.cameras == 2);
  frames.clear();
  header.returned = 1;
  CHECK(!decode() && frames.empty());
  header.returned = 0;
  header.rejected = 1;
  CHECK(!decode() && frames.empty());
  header.rejected = 0;
  header.reserved = 1;
  CHECK(!decode() && frames.empty());
  header.reserved = 0;
  header.extended = 1;
  CHECK(!decode() && frames.empty());
  header.extended = 0;
  header.addr = 0x123;
  CHECK(!decode() && frames.empty());
  header.addr = 0x124;
  batch = {};
  payload[0] ^= 1;
  CHECK(decode() && !batch.serial && frames[0].dat.size() == 8);
  payload[0] = 0x36;
  payload[1] = 0x11;
  CHECK(decode() && !batch.serial);

  MessageBuilder raw;
  auto frames_to_send = raw.initEvent().initSendcan(1);
  frames_to_send[0].setSrc(7);
  frames_to_send[0].setAddress(0x124);
  frames_to_send[0].setDat(kj::arrayPtr(payload, 24));
  pack_can_buffer(frames_to_send.asReader(), [](uint8_t *, size_t) { CHECK(false); });
}

void test_wrx_probe() {
  MessageBuilder config;
  auto cp = config.initEvent().initCarParams();
  cp.setCarFingerprint("SUBARU_WRX_2024");
  cp.setTransmissionType(cereal::CarParams::TransmissionType::MANUAL);
  cp.setDashcamOnly(true);
  cp.setPassive(true);
  auto safety = cp.initSafetyConfigs(1)[0];
  safety.setSafetyModel(cereal::CarParams::SafetyModel::NO_OUTPUT);
  CHECK(WrxProbe::profile(cp.asReader()));
  safety.setSafetyParam(1);
  CHECK(!WrxProbe::profile(cp.asReader()));
  safety.setSafetyParam(0);
  cp.setPassive(false);
  CHECK(!WrxProbe::profile(cp.asReader()));
  cp.setPassive(true);
  cp.setCarFingerprint("SUBARU_WRX_2026");
  CHECK(!WrxProbe::profile(cp.asReader()));

  uint64_t session = 0;
  uint32_t opens = 0, closes = 0, checks = 0;
  bool busy = false, bad_reply = false;
  uint32_t age = 10000, expected_age = 10000, slot = WRX_OBS_SLOT_NONE;
  WrxProbe probe([&](wrx_obs_wire_t q, wrx_obs_wire_t &r) -> std::optional<bool> {
    CHECK(q.magic == WRX_OBS_MAGIC && q.session && !q.reserved);
    r = q;
    if (q.kind == WRX_OBS_OPEN) {
      CHECK(!q.serial && !q.age_us);
      session = q.session;
      r.kind = WRX_OBS_OPENED;
      ++opens;
    } else if (q.kind == WRX_OBS_TIMED_CHECK) {
      CHECK(q.serial && q.session == session && q.age_us == expected_age);
      ++checks;
      if (busy) return std::nullopt;
      r.kind = age >= 20000 ? WRX_OBS_EXPIRED : WRX_OBS_FRESH;
      r.age_us = age;
      r.reserved = slot;
      if (bad_reply) ++r.serial;
    } else {
      CHECK(q.kind == WRX_OBS_CLOSE && !q.serial && !q.age_us && q.session == session);
      r.kind = WRX_OBS_CLOSED;
      ++closes;
    }
    return true;
  });
  health_t h = {};
  h.safety_mode_pkt = static_cast<uint8_t>(cereal::CarParams::SafetyModel::ELM327);
  probe.configure(true, true, h);  // OBD multiplexed
  h.safety_param_pkt = 1;
  probe.configure(false, true, h);
  probe.configure(true, false, h);
  CHECK(!opens);
  probe.configure(true, true, h);
  probe.configure(true, true, h);
  CHECK(probe.active() && opens == 1);

  auto answer = [&](uint64_t stamp, std::optional<uint64_t> observed = std::nullopt) {
    MessageBuilder msg;
    auto event = msg.initEvent();
    auto shadow = event.initCarStateSP().initWrxShadow();
    shadow.setVersion(3);
    shadow.setProbeBatchTime(stamp);
    shadow.setObservedBootTime(observed.value_or(stamp + 10000000ULL));
    probe.observe(event.asReader());
  };
  probe.receive({1, session, 1}, 100, true);
  answer(0);
  answer(101);
  CHECK(!checks);
  probe.receive({}, 102, true);  // no new camera
  answer(100);
  answer(100);  // already consumed
  CHECK(checks == 1);
  probe.receive({1, session, 1}, 110, true);  // duplicate serial
  answer(110);
  probe.receive({1, session, 2}, 120, true);
  probe.receive({1, 0, 0}, 121, true);  // plain camera revokes the token
  answer(120);
  probe.receive({2, session, 3}, 130, true);
  answer(130);
  probe.receive({1, session, 3}, 131, true);  // cannot recycle an ambiguous batch
  answer(131);
  probe.receive({1, session ^ 1, 4}, 140, true);
  answer(140);
  CHECK(checks == 1);
  age = 20000;
  slot = WRX_OBS_SLOT_IN_TIME;  // previous slot, even when the current check expires
  probe.receive({1, session, 5}, 150, true);
  answer(150);
  busy = true;
  probe.receive({1, session, 6}, 160, true);
  answer(160);
  busy = false;
  answer(160);  // no retry after a busy SPI bus
  CHECK(checks == 3 && probe.active());
  bad_reply = true;
  probe.receive({1, session, 7}, 170, true);
  answer(170);
  probe.configure(true, true, h);
  CHECK(!probe.active() && opens == 1 && closes == 1);
  MessageBuilder report;
  auto state = report.initEvent().initPandaStates(1)[0];
  probe.publish(state);
  auto result = state.getWrxObservation();
  CHECK(!result.getActive() && result.getChecks() == 2);
  CHECK(result.getFresh() == 1 && result.getExpired() == 1 && result.getBusy() == 1);
  CHECK(result.getMinFreshAgeUs() == 10000 && result.getMaxFreshAgeUs() == 10000);
  CHECK(result.getErrors() == 1 && result.getMissed() == 1);
  CHECK(result.getSlotInTime() == 1 && !result.getSlotExpired() && !result.getSlotInvalid());

  probe.configure(false, false, h);
  probe.configure(true, true, h);
  h.safety_mode_pkt = static_cast<uint8_t>(cereal::CarParams::SafetyModel::NO_OUTPUT);
  h.safety_param_pkt = 0;
  probe.configure(true, true, h);
  CHECK(!probe.active() && closes == 2);
  probe.configure(false, false, h);
  probe.configure(true, true, h);
  probe.receive({1, session, 1}, 200, false);
  answer(200);
  CHECK(!probe.active() && closes == 3 && checks == 4);

  probe.configure(false, false, h);
  probe.configure(true, true, h);
  bad_reply = false;
  // Missing, backwards, too early, too late and a value that would
  // alias 10000 us if narrowed to 32 bits before the range check.
  uint64_t serial = 0;
  for (uint64_t offset : {0ULL, 1ULL, 9999999ULL, 20000000ULL, (1ULL << 32) * 1000 + 10000000ULL}) {
    const uint64_t stamp = 300 + ++serial;
    probe.receive({1, session, serial}, stamp, true);
    answer(stamp, offset < 2 ? offset : stamp + offset);
    answer(stamp);  // invalid age consumed the tag
    CHECK(checks == 4);
  }
  expected_age = age = 19999;
  for (auto completed : {WRX_OBS_SLOT_NONE, WRX_OBS_SLOT_EXPIRED, WRX_OBS_SLOT_INVALID, WRX_OBS_SLOT_INVALID + 1U}) {
    slot = completed;
    const uint64_t stamp = 300 + ++serial;
    probe.receive({1, session, serial}, stamp, true);
    answer(stamp, stamp + 19999999ULL);
  }
  CHECK(!probe.active() && closes == 4 && checks == 8);
  probe.publish(state);
  auto timed = state.getWrxObservation();
  CHECK(timed.getChecks() == 3 && timed.getFresh() == 3 && timed.getErrors() == 1);
  CHECK(timed.getMissed() == 5 && !timed.getSlotInTime() && timed.getSlotExpired() == 1 && timed.getSlotInvalid() == 1);

  // A purported fresh receipt earlier than the supplied age is malformed.
  probe.configure(false, false, h);
  probe.configure(true, true, h);
  slot = WRX_OBS_SLOT_NONE;
  age = 19998;
  probe.receive({1, session, 1}, 500, true);
  answer(500, 500 + 19999000ULL);
  probe.publish(state);
  CHECK(!probe.active() && !state.getWrxObservation().getFresh() && state.getWrxObservation().getErrors() == 1);

  int attempts = 0;
  WrxProbe unsupported([&](wrx_obs_wire_t, wrx_obs_wire_t &) -> std::optional<bool> {
    ++attempts;
    return false;
  });
  for (int i = 0; i < 10; ++i) unsupported.configure(true, true, h);
  CHECK(!unsupported.active() && attempts == 1);
}

void test_can_protocol() {
  PandaTest(1, cereal::PandaState::PandaType::CUATRO).test_wrx_receive();
  test_wrx_probe();
  for (auto hw_type : {cereal::PandaState::PandaType::DOS, cereal::PandaState::PandaType::RED_PANDA}) {
    for (int can_list_size : {1, 3, 5, 10, 30, 60, 100, 200}) {
      PandaTest send_test(can_list_size, hw_type);
      send_test.test_can_send();

      PandaTest receive_test(can_list_size, hw_type);
      receive_test.test_can_recv();

      PandaTest chunked_receive_test(can_list_size, hw_type);
      chunked_receive_test.test_can_recv(0x40);
    }
  }
}

int main() {
  return run_native_test(test_can_protocol);
}
