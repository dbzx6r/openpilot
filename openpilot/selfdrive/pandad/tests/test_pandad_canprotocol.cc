#include <array>
#include <climits>
#include <thread>
#include <tuple>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/panda.h"
#include "selfdrive/pandad/wrx_command_client.h"
#include "selfdrive/pandad/wrx_command_router.h"
#include "selfdrive/pandad/wrx_probe.h"

struct PandaTest : public Panda {
  PandaTest(int can_list_size, cereal::PandaState::PandaType hw_type);
  void test_can_send();
  void test_can_recv(uint32_t chunk_size = 0);
  void test_chunked_can_recv();
  void test_wrx_receive();
  void test_wrx_timing();
  void test_wrx_delivery();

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
  std::array<uint8_t, sizeof(can_header) + 48> packet = {};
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
    uint32_t size = sizeof(header) + dlc_to_len[header.data_len_code];
    header.checksum = calculate_checksum(packet.data(), size);
    memcpy(packet.data(), &header, sizeof(header));
    bool ok = unpack_can_buffer(packet.data(), size, frames, &batch);
    CHECK(!size);
    return ok;
  };
  CHECK(decode());
  CHECK(batch.cameras == 1 && batch.session == session && batch.serial == serial);
  CHECK(batch.debug_slot());
  CHECK(frames.size() == 1 && frames[0].src == 2 && frames[0].address == 0x124);
  CHECK(frames[0].dat == std::string(reinterpret_cast<char *>(payload), 8));
  CHECK(decode() && batch.cameras == 2 && !batch.selected_serial);
  CHECK(!batch.debug_slot());
  batch = {};
  const uint64_t selected = serial - 1;
  header.data_len_code = 13;
  memcpy(payload + 24, &selected, 8);
  CHECK(decode() && batch.cameras == 1 && batch.selected_serial == selected && frames.back().dat.size() == 8);
  CHECK(batch.debug_slot());
  memcpy(payload + 24, &serial, 8);
  CHECK(!decode());  // same serial
  memset(payload + 24, 0, 8);
  CHECK(!decode());
  header.data_len_code = 14;
  batch = {};
  memcpy(payload + 24, &selected, 8);
  uint32_t elapsed_us = 18958;
  memcpy(payload + 32, &elapsed_us, 4);
  CHECK(decode() && batch.skipped_serial == selected && batch.skipped_us == elapsed_us && !batch.selected_serial);
  CHECK(!batch.debug_slot());
  CHECK(!WrxBatch{}.debug_slot());
  CHECK(frames.back().src == 2 && frames.back().dat.size() == 8);
  ++payload[47];
  CHECK(!decode());
  --payload[47];
  elapsed_us = 19000;
  memcpy(payload + 32, &elapsed_us, 4);
  CHECK(!decode());
  header.data_len_code = 12;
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

void PandaTest::test_wrx_delivery() {
  static_assert(WRX_TRACE_ADDR == 0x125 && WRX_TRACE_MAGIC == 0x314C5257 && sizeof(wrx_delivery_wire_t) == 64);
  using Bytes = std::vector<uint8_t>;
  auto append = [&](Bytes &buf, can_header header, const void *body) {
    const size_t pos = buf.size(), size = sizeof(header) + dlc_to_len[header.data_len_code];
    buf.resize(pos + size);
    header.checksum = 0;
    memcpy(buf.data() + pos, &header, sizeof(header));
    memcpy(buf.data() + pos + sizeof(header), body, size - sizeof(header));
    header.checksum = calculate_checksum(buf.data() + pos, size);
    memcpy(buf.data() + pos, &header, sizeof(header));
  };
  const wrx_delivery_wire_t trace{WRX_TRACE_MAGIC, UINT32_MAX, 0x1122334455667788ULL,
    0xfffff000U, 15904, 11234, 11456, 19123, 19234, 19345, 18345, 18890, WRX_TRACE_SUBMITTED, 20001, 15};
  can_header diag = {};
  diag.bus = 7;
  diag.addr = WRX_TRACE_ADDR;
  diag.data_len_code = 15;
  Bytes packet;
  append(packet, diag, &trace);
  // A partial or delayed trace has no camera, grant, timing hint or selection receipt.
  for (uint32_t split = 1; split < packet.size(); ++split) {
    WrxBatch batch;
    WrxDeliveryLog delivery;
    std::vector<can_frame> frames;
    uint32_t size = split;
    CHECK(unpack_can_buffer(packet.data(), size, frames, &batch, &delivery));
    CHECK(size == split && !delivery.record && frames.empty());
    size = packet.size();
    CHECK(unpack_can_buffer(packet.data(), size, frames, &batch, &delivery));
    CHECK(!size && frames.empty() && delivery.record && !delivery.duplicate);
    CHECK(!batch.cameras && !batch.session && !batch.serial && !batch.selected_serial && !batch.skipped_serial);
    CHECK(!batch.camera_age_us && !batch.debug_slot());
  }
  uint32_t size = packet.size();
  std::vector<can_frame> frames;
  CHECK(unpack_can_buffer(packet.data(), size, frames) && !size && frames.empty());

  // A previous delivery is distinct from this batch's real selected camera.
  std::array<uint8_t, 32> tag{0x26, 1};
  const uint64_t session = 0xaabbccdd11223344ULL, serial = trace.source_serial + 8, previous = serial - 1;
  memcpy(tag.data() + 8, &session, 8);
  memcpy(tag.data() + 16, &serial, 8);
  memcpy(tag.data() + 24, &previous, 8);
  can_header camera = {};
  camera.bus = 7;
  camera.addr = 0x124;
  camera.data_len_code = 13;
  for (int copies : {0, 1, 2}) {
    Bytes data;
    append(data, camera, tag.data());
    for (int i = 0; i < copies; ++i) append(data, diag, &trace);
    WrxBatch batch;
    WrxDeliveryLog delivery;
    frames.clear();
    size = data.size();
    CHECK(unpack_can_buffer(data.data(), size, frames, &batch, &delivery) && !size);
    CHECK(frames.size() == 1 && frames[0].src == 2 && frames[0].address == 0x124);
    CHECK(frames[0].dat == std::string(reinterpret_cast<const char *>(tag.data()), 8));
    CHECK(batch.cameras == 1 && batch.session == session && batch.serial == serial && batch.selected_serial == previous);
    CHECK(!batch.skipped_serial && !batch.camera_age_us && batch.debug_slot());
    MessageBuilder capture;
    auto event = capture.initEvent();
    event.initCan(1)[0].setAddress(0x124);
    event.setWrxSelectedCameraMonoTime(123);
    delivery.write(event, batch);
    auto words = capnp::messageToFlatArray(capture);
    capnp::FlatArrayMessageReader reader(words.asPtr());
    const auto out = reader.getRoot<cereal::Event>();
    CHECK(out.isCan() && out.getValid() && out.getCan().size() == 1 && out.getCan()[0].getAddress() == 0x124);
    CHECK(out.getWrxCameraSerial() == serial && out.getWrxSelectedCameraMonoTime() == 123);
    CHECK(!out.getWrxSkippedCameraMonoTime() && !out.hasWrxCommand() && out.hasWrxDelivery() == (copies == 1));
    if (copies == 1) {
      const auto d = out.getWrxDelivery();
      CHECK(d.getSequence() == trace.sequence && d.getSourceSerial() == trace.source_serial);
      CHECK(d.getSourceStampUs() == trace.source_stamp_us && d.getCameraStampUs() == trace.camera_stamp_us);
      CHECK(d.getDecisionUs() == trace.decision_us && d.getStageUs() == trace.stage_us && d.getConfirmUs() == trace.confirm_us);
      CHECK(d.getCommitUs() == trace.commit_us && d.getCommitDoneUs() == trace.commit_done_us);
      CHECK(d.getAngleUs() == trace.angle_us && d.getTorqueUs() == trace.torque_us && d.getFlags() == trace.flags);
      CHECK(d.getSubmitUs() == trace.submit_us && d.getCounter() == trace.counter);
    }
  }
  // Only the unique tagged camera can supply the event serial. An untagged
  // or ambiguous batch can still carry a delayed diagnostic.
  for (uint32_t count : {0U, 2U}) {
    WrxBatch batch;
    WrxDeliveryLog delivery;
    Bytes data = packet;
    for (uint32_t i = 0; i < count; ++i) append(data, camera, tag.data());
    frames.clear();
    size = data.size();
    CHECK(unpack_can_buffer(data.data(), size, frames, &batch, &delivery) && !size);
    CHECK(frames.size() == count && batch.cameras == count);
    MessageBuilder capture;
    auto event = capture.initEvent();
    event.initCan(count);
    delivery.write(event, batch);
    CHECK(!event.getWrxCameraSerial() && event.hasWrxDelivery());
  }
  for (int bad = 0; bad < 5; ++bad) {
    WrxDeliveryLog log;
    log.record = trace;
    if (bad == 0) log.record->sequence = 0;
    if (bad == 1) log.record->source_serial = 0;
    if (bad == 2) log.record->counter = 16;
    MessageBuilder capture;
    auto event = capture.initEvent(bad != 3);
    if (bad == 4) {
      event.initSendcan(0);
    } else {
      event.initCan(1);
    }
    log.write(event, WrxBatch{1, session, serial});
    CHECK(!event.hasWrxDelivery() && event.getWrxCameraSerial() == (bad < 3 ? serial : 0));
  }
  for (int bad = 0; bad < 7; ++bad) {
    auto header = diag;
    auto value = trace;
    if (bad == 0) value.magic ^= 1U << 24;
    if (bad == 1) header.data_len_code = 14;
    if (bad == 2) header.extended = 1;
    if (bad == 3) header.rejected = 1;
    if (bad == 4) header.returned = 1;
    if (bad == 5) header.reserved = 1;
    if (bad == 6) header.addr++;
    Bytes data;
    append(data, header, &value);
    frames.clear();
    WrxBatch batch;
    WrxDeliveryLog delivery;
    size = data.size();
    CHECK(!unpack_can_buffer(data.data(), size, frames, &batch, &delivery));
    CHECK(!size && frames.empty() && !delivery.record && !batch.cameras);
  }
  // A real bus packet with this address must keep its original payload.
  diag.bus = 2;
  Bytes data;
  append(data, diag, &trace);
  WrxDeliveryLog delivery;
  size = data.size();
  CHECK(unpack_can_buffer(data.data(), size, frames, nullptr, &delivery));
  CHECK(!size && !delivery.record && frames.size() == 1 && frames[0].address == WRX_TRACE_ADDR && frames[0].src == 2);
  CHECK(frames[0].dat == std::string(reinterpret_cast<const char *>(&trace), sizeof(trace)));
}

void PandaTest::test_wrx_timing() {
  std::array<uint8_t, sizeof(can_header) + 64> packet = {};
  can_header header = {};
  header.addr = 0x124;
  header.bus = 7;
  header.data_len_code = 15;
  auto *payload = packet.data() + sizeof(header);
  payload[0] = 0x26;
  payload[1] = 1;
  const uint64_t session = 0xaabbccdd11223344ULL, serial = 0x1111111122222222ULL;
  memcpy(payload + 8, &session, 8);
  memcpy(payload + 16, &serial, 8);
  auto seal = [&]() {
    header.checksum = 0;
    memcpy(packet.data(), &header, sizeof(header));
    header.checksum = calculate_checksum(packet.data(), packet.size());
    memcpy(packet.data(), &header, sizeof(header));
  };
  auto reject = [&]() {
    seal();  // valid outer checksum, invalid inner record
    std::vector<can_frame> frames;
    WrxBatch batch;
    uint32_t size = packet.size();
    CHECK(!unpack_can_buffer(packet.data(), size, frames, &batch));
    CHECK(!size && frames.empty() && !batch.camera_age_us && !batch.serial);
    size = packet.size();
    CHECK(!unpack_can_buffer(packet.data(), size, frames) && !size && frames.empty());
  };
  reject();  // unversioned DLC 15
  memcpy(payload + 24, "WRT1", 4);
  const std::string original(reinterpret_cast<char *>(payload), 8);
  for (uint32_t age : {0U, 1U, 9999U}) {
    memcpy(payload + 28, &age, 4);
    seal();
    for (uint32_t split = 1; split < packet.size(); ++split) {
      WrxBatch batch;
      std::vector<can_frame> frames;
      uint32_t size = split;
      CHECK(unpack_can_buffer(packet.data(), size, frames, &batch));
      CHECK(size == split && frames.empty() && !batch.camera_age_us);
      size = packet.size();
      CHECK(unpack_can_buffer(packet.data(), size, frames, &batch));
      CHECK(!size && batch.cameras == 1 && batch.session == session && batch.serial == serial);
      CHECK(batch.camera_age_us == age && !batch.selected_serial && !batch.skipped_serial && !batch.skipped_us);
      CHECK(frames.size() == 1 && frames[0].src == 2 && frames[0].address == 0x124 && frames[0].dat == original);
      size = packet.size();
      CHECK(unpack_can_buffer(packet.data(), size, frames, &batch));
      CHECK(batch.cameras == 2 && !batch.camera_age_us);
    }
  }
  for (uint32_t age : {10000U, UINT32_MAX}) {
    memcpy(payload + 28, &age, 4);
    reject();
  }
  memset(payload + 28, 0, 4);
  for (int i = 24; i < 64; ++i) {
    if (i >= 28 && i < 32) continue;
    payload[i] ^= 1;
    reject();
    payload[i] ^= 1;
  }
  for (int offset : {8, 16}) {
    for (int fill : {0, 255}) {
      memset(payload + offset, fill, 8);
      reject();
    }
    memcpy(payload + offset, offset == 8 ? &session : &serial, 8);
  }
  header.reserved = 1;
  reject();
  header.reserved = 0;
  payload[0] ^= 1;
  reject();
  payload[0] = 0x36;
  payload[1] = 0x11;
  reject();  // active camera with correct Subaru checksum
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
    if (q.kind == (opens < 2 ? WRX_OBS_OPEN : WRX_OBS_OPEN_TIMING)) {
      CHECK(!q.serial && !q.age_us);
      session = q.session;
      r.kind = WRX_OBS_OPENED;
      ++opens;
    } else if (q.kind == WRX_OBS_INTERVAL_CHECK) {
      CHECK(q.serial && q.session == session && q.age_us == expected_age);
      ++checks;
      if (busy) return std::nullopt;
      r.kind = age >= 20000 ? WRX_OBS_EXPIRED : WRX_OBS_FRESH;
      r.age_us = age;
      r.reserved = slot;
      if (slot == WRX_OBS_SLOT_IN_TIME) r.reserved |= 20000U << 16;
      if (slot == WRX_OBS_SLOT_EXPIRED) r.reserved |= 30000U << 16;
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
    shadow.setCanMonoTime(stamp + 1);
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
  CHECK(result.getMinCameraIntervalUs() == 20000 && result.getMaxCameraIntervalUs() == 20000);
  CHECK(result.getMaxDecisionAgeUs() == 10000 && result.getMaxReceiptDelayUs() == 0);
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
  CHECK(timed.getMinCameraIntervalUs() == 30000 && timed.getMaxCameraIntervalUs() == 30000);
  CHECK(timed.getMaxDecisionAgeUs() == 10001);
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
  WrxProbe unsupported([&](wrx_obs_wire_t q, wrx_obs_wire_t &r) -> std::optional<bool> {
    CHECK(q.kind == WRX_OBS_OPEN_TIMING);
    ++attempts;
    r = q;
    r.kind = WRX_OBS_REJECTED;
    return true;
  });
  for (int i = 0; i < 10; ++i) unsupported.configure(true, true, h);
  CHECK(!unsupported.active() && attempts == 1);
}

void test_wrx_passive_phase() {
  health_t h = {};
  h.safety_mode_pkt = static_cast<uint8_t>(cereal::CarParams::SafetyModel::NO_OUTPUT);
  uint64_t session = 0, now = 1000000000ULL, latency = 0;
  std::function<void()> during_exchange;
  uint32_t slot = WRX_OBS_SLOT_NONE;
  WrxProbe probe([&](wrx_obs_wire_t q, wrx_obs_wire_t &r) -> std::optional<bool> {
    r = q;
    if (q.kind == WRX_OBS_OPEN_TIMING) {
      session = q.session;
      r.kind = WRX_OBS_OPENED;
    } else if (q.kind == WRX_OBS_CLOSE) {
      r.kind = WRX_OBS_CLOSED;
    } else {
      CHECK(q.kind == WRX_OBS_INTERVAL_CHECK);
      if (during_exchange) during_exchange();
      now += latency;
      r.kind = WRX_OBS_FRESH;
      r.age_us = 15000;
      r.reserved = slot;
      if (slot == WRX_OBS_SLOT_IN_TIME) r.reserved |= 20000U << 16;
    }
    return true;
  }, [&]() { return now; });
  probe.configure(true, true, h);
  CHECK(probe.active());
  auto frame = [&](uint64_t id, uint64_t serial, std::optional<uint32_t> age) {
    WrxBatch batch{1, id, serial};
    batch.camera_age_us = age;
    const auto start = now;
    now += 500000;
    probe.receive(batch, now, true, start);
    const auto next = probe.poll_deadline(start);
    now = next ? next : start + 10000000;
    return next ? next - start : 0;
  };
  CHECK(!frame(session, 1, 8000));
  CHECK(!frame(session ^ 1, 2, 8000));
  CHECK(!frame(session, 2, 8000));
  CHECK(!frame(session, 3, std::nullopt));
  CHECK(!frame(session, 4, 8000));
  CHECK(!frame(session, 5, 10000));
  CHECK(!frame(session, 6, 8000));
  for (int i = 7; i < 12; ++i) CHECK(frame(session, i, 8000) == 9000000);
  CHECK(frame(session, 12, 8000) == 10000000);
  MessageBuilder msg;
  auto ps = msg.initEvent().initPandaStates(1)[0];
  probe.publish(ps);
  CHECK(ps.getWrxObservation().getPollAdvanceUs() == 5000);
  CHECK(ps.getWrxObservation().getLastDequeueAgeUs() == 8000);
  CHECK(ps.getWrxObservation().getDequeueSamples() == 10);
  CHECK(!ps.getWrxObservation().getChecks());

  auto observe = [&](uint64_t serial, uint64_t elapsed, uint32_t previous) {
    now += 20000000;
    const auto stamp = now;
    probe.receive({1, session, serial}, stamp, true);
    MessageBuilder shadow_msg;
    auto event = shadow_msg.initEvent();
    auto shadow = event.initCarStateSP().initWrxShadow();
    shadow.setVersion(3);
    shadow.setProbeBatchTime(stamp);
    shadow.setCanMonoTime(stamp + 1);
    shadow.setObservedBootTime(stamp + 11000000);
    now += 12000000;
    latency = elapsed;
    slot = previous;
    probe.observe(event.asReader(), now);
    probe.publish(ps);
    return ps.getWrxObservation();
  };
  // Simulate a worker holding the session lock during an interval
  // exchange. The CAN thread must retain the adjusted polling phase.
  uint64_t wake = 0;
  during_exchange = [&]() {
    std::thread receiver([&]() { wake = probe.poll_deadline(now); });
    receiver.join();
  };
  auto late = observe(13, 1000000, WRX_OBS_SLOT_NONE);
  during_exchange = {};
  CHECK(wake == now - latency + 10000000ULL);
  CHECK(late.getActive() && late.getDelayedReplies() == 1 && late.getDelayedFresh() == 1);
  CHECK(!late.getFresh() && !late.getSlotInTime() && !late.getErrors());
  auto prompt = observe(14, 999999, WRX_OBS_SLOT_IN_TIME);
  CHECK(prompt.getFresh() == 1 && !prompt.getSlotInTime());
  CHECK(!observe(15, 1100000, WRX_OBS_SLOT_IN_TIME).getSlotInTime());
  CHECK(!observe(16, 500000, WRX_OBS_SLOT_IN_TIME).getSlotInTime());
  auto good = observe(17, 500000, WRX_OBS_SLOT_IN_TIME);
  CHECK(good.getChecks() == 5 && good.getFresh() == 3 && good.getSlotInTime() == 1);
  CHECK(observe(18, 1000000, WRX_OBS_SLOT_INVALID).getSlotInvalid() == 1);
  CHECK(observe(19, 1000000, WRX_OBS_SLOT_NONE).getErrors() == 1);
  CHECK(!probe.active() && !probe.poll_deadline(now));
  probe.configure(false, false, h);
  probe.configure(true, true, h);
  CHECK(!frame(session, 1, 8000));
  probe.publish(ps);
  CHECK(!ps.getWrxObservation().getPollAdvanceUs() && !ps.getWrxObservation().getDelayedReplies());
}

void test_wrx_probe_cleanup() {
  health_t h = {};
  h.safety_mode_pkt = static_cast<uint8_t>(cereal::CarParams::SafetyModel::NO_OUTPUT);
  h.uptime_pkt = 20;
  h.car_harness_status_pkt = 1;
  unsigned opens = 0, closes = 0, checks = 0;
  uint64_t board_session = 0;
  bool drop = false;
  WrxProbe probe([&](wrx_obs_wire_t q, wrx_obs_wire_t &r) -> std::optional<bool> {
    r = q;
    if (q.kind == WRX_OBS_OPEN_TIMING) {
      CHECK(!board_session && q.session);
      board_session = q.session;
      if (++opens == 1) return false;  // board opened, host lost the response
      r.kind = WRX_OBS_OPENED;
    } else if (q.kind == WRX_OBS_CLOSE) {
      CHECK(q.session == board_session);
      if (++closes == 1) return std::nullopt;  // SPI busy, no request reached the board
      board_session = 0;
      r.kind = WRX_OBS_CLOSED;
    } else {
      CHECK(q.kind == WRX_OBS_INTERVAL_CHECK && q.session == board_session);
      ++checks;
      if (drop) return false;
      r.kind = WRX_OBS_FRESH;
      r.reserved = WRX_OBS_SLOT_IN_TIME;  // impossible completion on a first check
    }
    return true;
  });
  probe.configure(true, true, h);
  CHECK(!probe.active() && opens == 1 && closes == 1 && board_session);
  probe.receive({1, board_session, 1}, 500, true);
  MessageBuilder msg;
  auto event = msg.initEvent();
  auto shadow = event.initCarStateSP().initWrxShadow();
  shadow.setVersion(3);
  shadow.setProbeBatchTime(500);
  shadow.setCanMonoTime(501);
  shadow.setObservedBootTime(10000500);
  probe.observe(event.asReader());
  probe.configure(true, true, h);
  probe.configure(true, true, h);
  CHECK(!probe.active() && !board_session && opens == 1 && closes == 2 && !checks);

  probe.configure(false, false, h);
  for (uint16_t flag : std::array<uint16_t, 3>{HEALTH_FLAG_HEARTBEAT_DISABLED, HEALTH_FLAG_NMI_RESET, HEALTH_FLAG_HARDFAULT_RESET}) {
    h.flags_pkt = flag;
    probe.configure(true, true, h);
  }
  h.flags_pkt = 0;
  h.fault_status_pkt = 1;
  probe.configure(true, true, h);
  CHECK(!probe.active() && opens == 1);
  h.fault_status_pkt = 0;

  for (int reset = 0; reset < 2; ++reset) {
    probe.configure(false, false, h);
    probe.configure(true, true, h);
    CHECK(probe.active());
    health_t changed = h;
    if (reset == 0) changed.uptime_pkt = 1;
    else changed.car_harness_status_pkt = 2;
    probe.configure(true, true, changed);
    CHECK(!probe.active() && !board_session);
  }
  probe.configure(false, false, h);
  probe.configure(true, true, h);
  probe.receive({1, board_session, 1}, 500, true);
  probe.observe(event.asReader());
  CHECK(!probe.active() && !board_session && checks == 1);
  MessageBuilder report;
  auto ps = report.initEvent().initPandaStates(1)[0];
  probe.publish(ps);
  auto result = ps.getWrxObservation();
  CHECK(result.getErrors() == 1 && !result.getFresh() && !result.getChecks() && !result.getSlotInTime());

  drop = true;
  for (bool health_loss : {false, true}) {
    probe.configure(false, false, h);
    probe.configure(true, true, h);
    probe.receive({1, board_session, 1}, 500, true);
    const unsigned before = checks;
    if (health_loss) probe.stop(true);  // failed Panda health read
    probe.observe(event.asReader());  // otherwise fail the timed exchange
    probe.observe(event.asReader());
    probe.configure(true, true, h);
    CHECK(!probe.active() && !board_session && checks == before + (health_loss ? 0 : 1));
    probe.publish(ps);
    CHECK(ps.getWrxObservation().getErrors() == 1 && !ps.getWrxObservation().getChecks());
  }
}

void test_wrx_probe_metadata() {
  health_t h = {};
  h.safety_mode_pkt = static_cast<uint8_t>(cereal::CarParams::SafetyModel::NO_OUTPUT);
  unsigned opens = 0, closes = 0, checks = 0;
  uint64_t session = 0;
  WrxProbe probe([&](wrx_obs_wire_t q, wrx_obs_wire_t &r) -> std::optional<bool> {
    r = q;
    if (q.kind == WRX_OBS_OPEN_TIMING) {
      session = q.session;
      ++opens;
      r.kind = WRX_OBS_OPENED;
    } else if (q.kind == WRX_OBS_CLOSE) {
      CHECK(q.session == session);
      if (++closes != 2) return false;  // lost CLOSE, then persistent failure on the next session
      r.kind = WRX_OBS_CLOSED;
    } else {
      ++checks;
      r.kind = WRX_OBS_FRESH;
    }
    return true;
  });
  probe.configure(true, true, h);
  probe.check_shadow(nanos_since_boot() + 100000000ULL);  // never received a first row
  CHECK(!probe.active() && closes == 1);
  probe.configure(true, true, h);
  CHECK(closes == 2 && opens == 1);
  probe.configure(false, false, h);
  probe.configure(true, true, h);
  CHECK(probe.active() && opens == 2);

  MessageBuilder msg;
  auto event = msg.initEvent();
  auto shadow = event.initCarStateSP().initWrxShadow();
  shadow.setVersion(3);
  uint64_t observed = nanos_since_boot();
  for (uint64_t i = 0; i < 7; ++i) {
    const uint64_t stamp = observed + 10000000ULL;
    observed = stamp + 10000000ULL;
    probe.receive({1, session, i + 1}, stamp, true);
    shadow.setProbeBatchTime(stamp);
    shadow.setObservedBootTime(observed);
    shadow.setCameraBatchTime(i == 0 ? stamp : 0);
    shadow.setCameraSelected(i == 1);
    shadow.setCameraRequest(i == 2);
    shadow.setCanMonoTime(i == 3 ? stamp : i == 4 ? observed + 1 : stamp + 1);
    event.setValid(i != 6);
    probe.observe(event.asReader(), i == 5 ? observed - 1 : observed);
    // A corrected replay may not revive the same observation.
    event.setValid(true);
    shadow.setCameraBatchTime(0);
    shadow.setCameraSelected(false);
    shadow.setCameraRequest(false);
    shadow.setCanMonoTime(stamp + 1);
    probe.observe(event.asReader(), observed);
  }
  MessageBuilder report;
  auto ps = report.initEvent().initPandaStates(1)[0];
  probe.publish(ps);
  CHECK(!checks && ps.getWrxObservation().getMissed() == 7 && ps.getWrxObservation().getUnmatched() == 7);
  probe.check_shadow(observed + 99999999ULL);
  CHECK(probe.active());
  probe.observe(event.asReader(), observed + 100000000ULL);  // stale replay cannot keep a session alive
  probe.check_shadow(observed + 100000000ULL);
  CHECK(!probe.active() && closes == 3);
  for (int i = 0; i < 10; ++i) probe.configure(true, true, h);
  CHECK(!probe.active() && closes == 4 && opens == 2 && !checks);
}

// Advance the injected host clock inside each positive SPI exchange. The
// response age represents a board sample, never a host clock adjustment.
static wrx_cmd_wire_t wrx_reply(const wrx_cmd_wire_t &req, uint64_t &now, uint32_t stage_age, uint32_t confirm_age) {
  wrx_cmd_wire_t reply{WRX_CMD_MAGIC, WRX_CMD_ACCEPTED, req.session, req.serial, {}};
  uint32_t age = 0;
  if (req.kind == WRX_CMD_OPEN) {
    reply.kind = WRX_CMD_OPENED;
  } else if (req.kind == WRX_CMD_CLOSE) {
    reply.kind = WRX_CMD_CLOSED;
  } else if (req.kind == WRX_CMD_SKIP) {
    reply.kind = WRX_CMD_SKIPPED;
  } else if (req.kind >= WRX_CMD_COMMIT_BASE) {
    reply.kind = WRX_CMD_COMMITTED;
  } else if (req.kind >= WRX_CMD_CONFIRM_BASE) {
    reply.kind = WRX_CMD_CONFIRMED;
    age = confirm_age;
  } else if (req.kind >= 10000U) {
    reply.kind = WRX_CMD_STAGED;
    age = stage_age;
  } else {
    CHECK(req.kind == WRX_CMD_WITHDRAW);
  }
  for (size_t i = 0; i < 4; ++i) reply.data[i] = static_cast<uint8_t>(age >> (8 * i));
  if (req.kind >= 10000U) ++now;
  return reply;
}

void test_wrx_command() {
  using Data = WrxCommandClient::Data;
  const Data proposal = {0x67, 0x12, 0, 0, 0, 0, 0, 0x30};
  const Data withdrawal = {0x27, 0x02};
  uint64_t now = 10000000000ULL, session = 0;
  std::vector<wrx_cmd_wire_t> requests;
  auto exchange = [&](wrx_cmd_wire_t req, wrx_cmd_wire_t &reply, uint64_t expires) {
    CHECK(req.magic == WRX_CMD_MAGIC && req.session);
    requests.push_back(req);
    if (req.kind == WRX_CMD_OPEN) session = req.session;
    CHECK(req.session == session);
    if (req.kind == WRX_CMD_OPEN || req.kind == WRX_CMD_CLOSE) {
      CHECK(!req.serial && expires == UINT64_MAX);
      for (uint8_t b : req.data) CHECK(!b);
    } else {
      CHECK(req.serial);
      CHECK(req.kind == WRX_CMD_WITHDRAW || (req.kind >= 10000 && req.kind < 20000) ||
            (req.kind >= WRX_CMD_CONFIRM_BASE + 10000 && req.kind < WRX_CMD_CONFIRM_BASE + 20000) ||
            (req.kind >= WRX_CMD_COMMIT_BASE + 19000 && req.kind < WRX_CMD_COMMIT_BASE + 20000));
      const auto &expected = req.kind == WRX_CMD_WITHDRAW ? withdrawal : proposal;
      CHECK(std::equal(expected.begin(), expected.end(), req.data));
      CHECK(expires > now);
    }
    reply = wrx_reply(req, now, req.kind, 19000U);
    return true;
  };
  auto clock = [&]() { return now; };
  WrxCommandClient client(exchange, clock);
  CHECK(!client.stage(now, now, proposal) && requests.empty());
  CHECK(client.open() && !client.open() && requests.size() == 1);
  const uint64_t first = now;
  client.receive({1, session, 0x123456789abcdef0ULL}, first, true);
  now += 18000000;
  client.receive({}, now, true);
  CHECK(client.stage(first, first + 10000999, proposal));
  CHECK(requests.back().serial == 0x123456789abcdef0ULL && requests.back().kind == 10000);
  CHECK(!client.stage(first, now, proposal) && requests.size() == 2);
  CHECK(client.withdraw(first, withdrawal));
  CHECK(requests.back().serial == 0x123456789abcdef0ULL && requests.back().kind == WRX_CMD_WITHDRAW);
  CHECK(!client.withdraw(first, withdrawal) && requests.size() == 3);
  CHECK(client.close() && !client.open() && !client.close() && requests.size() == 4);

  const uint32_t confirm_kind = WRX_CMD_CONFIRM_BASE + 12000U;
  const uint32_t commit_kind = WRX_CMD_COMMIT_BASE + 19000U;
  for (int fault = 0; fault < 9; ++fault) {
    WrxCommandClient release(exchange, clock);
    CHECK(release.open());
    const auto origin = now;
    const auto decision = origin + 11000000;
    CHECK(release.receive({1, session, 22}, origin, true));
    now = decision;
    WrxStageReceipt stage, confirm;
    CHECK(release.stage(origin, decision, proposal, &stage));
    CHECK(stage.start_ns == decision && stage.end_ns == now && stage.age_us == 11000 && !stage.confirm_ns);
    now = origin + (fault == 1 ? 20000000 : 19000999);
    if (fault == 2) CHECK(release.withdraw(origin, withdrawal));
    auto bytes = proposal;
    if (fault == 3) {
      ++bytes[0];
      ++bytes[5];  // valid checksum, different angle
    }
    const auto count = requests.size();
    const auto when = fault == 4 ? origin + 18999999 : fault == 5 ? now + 1 : now;
    const bool ok = fault == 0 || fault == 8;
    CHECK(release.confirm(origin + (fault == 6), decision + (fault == 7), when, stage.end_ns, bytes, &confirm) == ok);
    CHECK(requests.size() == count + ok);
    if (ok) {
      CHECK(requests.back().kind == WRX_CMD_CONFIRM_BASE + 11000U && requests.back().serial == 22);
      CHECK(confirm.start_ns == when && confirm.end_ns == now && confirm.confirm_ns == when && confirm.age_us == 19000);
      CHECK(!release.confirm(origin, decision, now, stage.end_ns, bytes) && requests.size() == count + 1);
      if (fault == 8) CHECK(release.withdraw(origin, withdrawal));
      else {
        ++now;
        CHECK(release.commit(origin, decision, when, now, confirm.end_ns, bytes));
        CHECK(requests.back().kind == commit_kind && requests.back().serial == 22);
        CHECK(release.receive({1, session, 23}, ++now, true));
      }
    }
    CHECK(release.close());
  }

  // Wrong batch, ambiguous observation, stale serial, invalid timing or
  // payload: never retag a decision or retry a consumed observation.
  WrxCommandClient bounds(exchange, clock);
  CHECK(bounds.open());
  const auto before = requests.size();
  for (int i = 0; i < 10; ++i) {
    const uint64_t stamp = now;
    const uint64_t serial = 100 + i;
    bounds.receive({i == 0 ? 2U : 1U, i == 1 ? session ^ 1U : session, i == 2 ? 100U : serial}, stamp, true);
    now += i == 6 ? 20000000 : 19000000;
    const uint64_t decision = i == 4 ? stamp + 9999999 : i == 5 ? now + 1 : now;
    Data payload = i == 7 ? withdrawal : proposal;
    if (i == 8) ++payload[0];
    if (i == 9) bounds.receive({1, session, serial}, now, true);
    CHECK(!bounds.stage(i == 3 ? stamp - 1 : stamp, decision, payload));
    CHECK(!bounds.stage(stamp, stamp + 11000000, proposal));
  }
  CHECK(requests.size() == before);
  const auto stamp = ++now;  // strictly newer than the rejected replay
  bounds.receive({1, session, 110}, stamp, true);
  now += 19999998;  // 1 ns exchange must still finish before the cutoff
  CHECK(bounds.stage(stamp, now, proposal) && requests.back().kind == 19999);
  CHECK(!bounds.withdraw(stamp - 1, withdrawal));
  CHECK(requests.back().kind == WRX_CMD_CLOSE && !bounds.withdraw(stamp, withdrawal));

  // A missing ACK could follow a successful operation. Never assume
  // acceptance, repeat the request or resume this session after a fault.
  for (uint32_t fault_kind : {WRX_CMD_OPEN, 12000U, confirm_kind, commit_kind, WRX_CMD_WITHDRAW, WRX_CMD_CLOSE}) {
    for (int fault = 0; fault < 6; ++fault) {
      requests.clear();
      WrxCommandClient test([&](wrx_cmd_wire_t req, wrx_cmd_wire_t &reply, uint64_t expires) {
        exchange(req, reply, expires);
        if (req.kind != fault_kind) return true;
        if (fault == 0) return false;
        if (fault == 1) ++reply.magic;
        if (fault == 2) ++reply.kind;
        if (fault == 3) ++reply.session;
        if (fault == 4) ++reply.serial;
        if (fault == 5) ++reply.data[7];
        return true;
      }, clock);
      CHECK(test.open() == (fault_kind != WRX_CMD_OPEN));
      const auto original = now;
      test.receive({1, session, 7}, original, true);
      now += 12000000;
      const auto decision = now;
      WrxStageReceipt stage, confirm;
      CHECK(test.stage(original, decision, proposal, &stage) == (fault_kind != WRX_CMD_OPEN && fault_kind != 12000U));
      if (fault_kind == confirm_kind || fault_kind == commit_kind) {
        now += 7000000;
        const auto confirmation = now;
        CHECK(test.confirm(original, decision, confirmation, stage.end_ns, proposal, &confirm) == (fault_kind == commit_kind));
        if (fault_kind == commit_kind) {
          ++now;
          CHECK(!test.commit(original, decision, confirmation, now, confirm.end_ns, proposal));
        }
      }
      CHECK(test.withdraw(original, withdrawal) == (fault_kind == WRX_CMD_CLOSE));
      CHECK(!test.close() && !test.open());
      CHECK(requests.back().kind == WRX_CMD_CLOSE);
      const auto count = requests.size();
      test.receive({1, session, 8}, now, true);
      CHECK(!test.stage(now, now, proposal) && !test.withdraw(original, withdrawal));
      CHECK(requests.size() == count);
      CHECK(std::count_if(requests.begin(), requests.end(), [&](const auto &req) { return req.kind == fault_kind; }) == 1);
    }
  }
}

void test_wrx_router() {
  using Router = WrxCommandRouter;
  for (uint16_t ae : {0, 1024, 3072, 5120}) {
    CHECK(Router::session_matches("acc:123", 123, ae) == (ae == 0));
    CHECK(Router::session_matches("123", 123, ae) == (ae != 0));
    CHECK(!Router::session_matches("acc:123", 124, ae));
    CHECK(!Router::session_matches("acc:0123", 123, ae));
    CHECK(!Router::session_matches("acc:0", 0, ae));
  }
  using State = Router::State;
  using CP = Router::CP;
  using Data = WrxCommandClient::Data;
  const Data proposal = {0x67, 0x12, 0, 0, 0, 0, 0, 0x30};
  const Data withdrawal = {0x27, 0x02};

  MessageBuilder config;
  auto cp = config.initEvent().initCarParams();
  cp.setCarFingerprint("SUBARU_WRX_2024");
  cp.setTransmissionType(CP::TransmissionType::MANUAL);
  cp.setSteerControlType(CP::SteerControlType::ANGLE);
  cp.setPassive(false);
  auto safety = cp.initSafetyConfigs(1)[0];
  safety.setSafetyModel(CP::SafetyModel::SUBARU);
  safety.setSafetyParam(25);
  CHECK(Router::matches(cp.asReader(), cp.asReader(), 2));
  CHECK(!Router::matches({}, cp.asReader(), 2));
  cp.setFlags(128);
  CHECK(!Router::matches(cp.asReader(), cp.asReader(), 2));
  CHECK(Router::matches(cp.asReader(), cp.asReader(), 6));
  cp.setPassive(true);
  CHECK(!Router::profile(cp.asReader()));
  cp.setPassive(false);
  cp.setAlternativeExperience(1025);
  CHECK(!Router::profile(cp.asReader()));
  cp.setAlternativeExperience(1024);
  safety.setSafetyParam(9);
  CHECK(!Router::profile(cp.asReader()));
  safety.setSafetyParam(25);

  health_t h{};
  h.safety_mode_pkt = static_cast<uint8_t>(CP::SafetyModel::SUBARU);
  h.safety_param_pkt = 25;
  h.alternative_experience_pkt = 1024;
  h.flags_pkt = HEALTH_FLAG_IGNITION_CAN;
  h.car_harness_status_pkt = 1;
  uint64_t now = 1000000000, session = 0, stamp = 0;
  std::vector<uint32_t> requests;
  uint32_t reject = UINT32_MAX;
  unsigned dropped = 0;
  uint32_t stage_age = 12000, confirm_age = 19100;
  int64_t stage_duration = 1;
  bool legacy = false;
  Router router([&](wrx_cmd_wire_t req, wrx_cmd_wire_t &reply, uint64_t expires) {
    if (req.kind == WRX_CMD_OPEN) session = req.session;
    CHECK(session && req.session == session && now < expires);
    requests.push_back(req.kind);
    if (dropped) {
      --dropped;
      CHECK(req.kind == WRX_CMD_WITHDRAW || req.kind == WRX_CMD_CLOSE);
      return false;
    }
    if (req.kind == WRX_CMD_CLOSE && requests.size() >= 2 && requests[requests.size() - 2] == WRX_CMD_CLOSE) {
      CHECK(expires == stamp + 20000000);
    }
    reply = wrx_reply(req, now, stage_age, confirm_age);
    if (req.kind == 11000U) {
      now = now - 1 + stage_duration;
      if (legacy) reply = {0x34585257U, WRX_CMD_ACCEPTED, req.session, req.serial, {}};
    }
    if (req.kind == WRX_CMD_SKIP) {
      CHECK(req.serial == 6 && req.data[0] == 5 && expires == stamp + 20000000);
      for (int j = 1; j < 8; ++j) CHECK(!req.data[j]);
      reply.kind = WRX_CMD_SKIPPED;
    }
    return req.kind != reject;
  }, [&]() { return now; });
  WrxStageReceipt receipt;
  std::function<bool(const WrxStageReceipt &)> publish;
  auto send = [&](const Data *payload, bool valid, int count = 0, int offset = 0,
                  uint64_t confirmation = 0, uint64_t commit = 0, uint64_t echo = UINT64_MAX) {
    MessageBuilder msg;
    auto evt = msg.initEvent();
    evt.setLogMonoTime(now + offset);
    evt.setValid(valid);
    evt.initSendcan(count);
    if (payload) {
      auto command = evt.initWrxCommand();
      command.setCameraMonoTime(stamp);
      command.setDecisionMonoTime(stamp + 11000000);
      command.setConfirmMonoTime(confirmation);
      command.setCommitMonoTime(commit);
      command.setReceiptEndNs(echo != UINT64_MAX ? echo : confirmation ? receipt.end_ns : 0);
      command.setData(kj::arrayPtr(payload->data(), payload->size()));
    }
    if (publish) return router.consume_and_publish(evt.asReader(), publish);
    return router.consume(evt.asReader(), &receipt);
  };
  auto start = [&](bool grant = true) {
    CHECK(router.configure(false, false, {}, h) == State::UNAVAILABLE);
    requests.clear();
    receipt = {};
    reject = UINT32_MAX;
    h.controls_allowed_sp_pkt = 0;
    CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
    CHECK(requests.size() == 1 && requests[0] == WRX_CMD_OPEN);
    now += 100000000;
    h.controls_allowed_sp_pkt = grant;
    CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
    stamp = now;
    router.receive({1, session, 5}, stamp, true);
    now += 12000000;
  };
  auto fault = [&]() {
    CHECK(router.state() == State::FAULT && requests.back() == WRX_CMD_CLOSE);
    const auto count = requests.size();
    CHECK(router.configure(true, true, cp.asReader(), h) == State::FAULT);
    CHECK(send(&proposal, true) && send(nullptr, true, 1) && count == requests.size());
  };

  CHECK(!send(nullptr, true, 1) && send(&proposal, true, 1));
  CHECK(router.configure(true, false, cp.asReader(), h) == State::UNAVAILABLE);
  CHECK(router.configure(true, true, cp.asReader(), h, now - 150000001) == State::UNAVAILABLE);
  CHECK(router.configure(true, true, cp.asReader(), h, now + 1) == State::UNAVAILABLE);
  h.controls_allowed_sp_pkt = 1;
  CHECK(router.configure(true, true, cp.asReader(), h) == State::UNAVAILABLE && requests.empty());
  start();
  CHECK(send(nullptr, true) && requests.size() == 1);
  CHECK(send(&proposal, true) && requests.back() == 11000);
  CHECK(send(&withdrawal, false) && requests.back() == WRX_CMD_WITHDRAW);
  CHECK(router.state() == State::READY);
  router.stop();
  fault();

  // Conventional cruise grants both axes together. A lateral-only
  // report in this profile closes the client until the next ignition.
  cp.setAlternativeExperience(0);
  h.alternative_experience_pkt = 0;
  start(false);
  h.flags_pkt |= HEALTH_FLAG_CONTROLS_ALLOWED;
  h.controls_allowed_sp_pkt = 3;
  CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
  CHECK(send(&proposal, true) && requests.back() == 11000);
  now += 10000000;
  h.flags_pkt = HEALTH_FLAG_IGNITION_CAN;
  h.controls_allowed_sp_pkt = 1;
  CHECK(router.configure(true, true, cp.asReader(), h) == State::FAULT);
  fault();
  cp.setAlternativeExperience(1024);
  h.alternative_experience_pkt = 1024;

  for (int i = 0; i < 9; ++i) {
    start();
    if (i != 1) CHECK(send(&proposal, true));
    now = stamp + 19100000;
    if (i == 2) router.receive({1, session, 6}, now, true);
    if (i == 3) {
      h.controls_allowed_sp_pkt = 0;
      CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
    }
    if (i == 4) reject = WRX_CMD_CONFIRM_BASE + 12000;
    CHECK(send(i == 5 ? &withdrawal : &proposal, i != 6, 0, i == 7 ? -1 : 0, now));
    if (i == 0 || i == 8) {
      CHECK(requests.back() == WRX_CMD_CONFIRM_BASE + 12000 && router.state() == State::READY);
      if (i == 0) {
        CHECK(send(&withdrawal, false) && requests.back() == WRX_CMD_WITHDRAW);
        router.stop();
      } else {
        CHECK(send(&proposal, true, 0, 0, now));  // duplicate
      }
    }
    fault();
  }

  for (int i = 0; i < 5; ++i) {
    start();
    CHECK(send(&proposal, true));
    now = stamp + 19100000;
    CHECK(send(&proposal, true, 0, 0, now) && router.state() == State::READY);
    const auto when = receipt.confirm_ns;
    now += 100000;
    CHECK(send(&proposal, true, 0, 0, when, now) && requests.back() == WRX_CMD_COMMIT_BASE + 19100 && !receipt.end_ns);
    now += 1000000;
    const WrxBatch batch{1, session, i == 2 ? 7U : 6U, i == 1 ? 0U : i == 3 ? 4U : 5U};
    CHECK(router.receive(batch, now, i != 4) == (i == 0 ? stamp : 0));
    if (i < 2) CHECK(router.state() == State::READY);
    else fault();
  }

  // Each exchange has a positive duration strictly below one ms. A
  // previous-version reply or invalid measurement never produces a receipt.
  static_assert(WRX_CMD_MAGIC == 0x35585257U);
  for (int64_t duration : {-1, 0, 1000000}) {
    start();
    stage_duration = duration;
    CHECK(send(&proposal, true) && !receipt.end_ns);
    fault();
  }
  stage_duration = 1;
  for (uint32_t age : {0U, 10999U, 20000U, UINT32_MAX}) {
    start();
    stage_age = age;
    CHECK(send(&proposal, true) && !receipt.end_ns);
    fault();
  }
  stage_age = 15000;
  start();
  legacy = true;
  CHECK(send(&proposal, true) && !receipt.end_ns);
  fault();
  legacy = false;

  // The board saw this camera 3 ms before the host batch. An early host
  // wake only requests a measurement. No selection until a third vote.
  auto stage = [&]() {
    start();
    CHECK(send(&proposal, true) && receipt.camera_ns == stamp && receipt.decision_ns == stamp + 11000000);
    CHECK(!receipt.confirm_ns && receipt.age_us == stage_age && receipt.start_ns + 1 == receipt.end_ns);
    CHECK(receipt.start_ns == stamp + 12000000 && now == receipt.end_ns);
    now += 4000000;
  };
  auto preliminary = [&]() {
    stage();
    const auto when = now;
    CHECK(send(&proposal, true, 0, 0, when));
    CHECK(requests.back() == WRX_CMD_CONFIRM_BASE + stage_age);
    CHECK(receipt.confirm_ns == when && receipt.age_us == confirm_age && receipt.end_ns == now);
    CHECK(when < stamp + 19000000 && receipt.start_ns == when && receipt.end_ns == when + 1);
    return when;
  };
  stage();
  CHECK(send(&proposal, true, 0, 0, now - 1) && !receipt.end_ns);  // too early by one ns
  fault();
  stage();
  CHECK(send(&proposal, true, 0, 0, now, 0, receipt.end_ns + 1) && !receipt.end_ns);
  fault();
  for (uint32_t age : {0U, 18999U, 20000U, UINT32_MAX}) {
    stage();
    confirm_age = age;
    CHECK(send(&proposal, true, 0, 0, now) && !receipt.end_ns);
    fault();
  }
  stage_age = 19500;
  confirm_age = 19499;  // valid release range but earlier than STAGE
  start();
  CHECK(send(&proposal, true) && receipt.age_us == stage_age);
  CHECK(send(&proposal, true, 0, 0, now) && !receipt.end_ns);
  fault();
  stage_age = 15000;
  confirm_age = 19100;
  preliminary();
  CHECK(!router.receive({1, session, 6, 5}, ++now, true));  // no COMMIT
  fault();

  // Replay, mismatched origins, a lost receipt, stale publication or
  // missing health cannot turn either intermediate ACK into authority.
  enum class Error { MISSING, OLD, EARLY, FUTURE, CHANGED, ANGLE, DENIED, LATE, LATE_ACK, REPEAT };
  for (auto error : {Error::MISSING, Error::OLD, Error::EARLY, Error::FUTURE, Error::CHANGED, Error::ANGLE,
                     Error::DENIED, Error::LATE, Error::LATE_ACK, Error::REPEAT}) {
    const auto when = preliminary();
    ++now;
    auto bytes = proposal;
    if (error == Error::ANGLE) {
      ++bytes[0];
      ++bytes[5];
    }
    if (error == Error::DENIED) {
      h.controls_allowed_sp_pkt = 0;
      CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
    }
    if (error == Error::LATE || error == Error::LATE_ACK) now = when + 1000000 - (error == Error::LATE_ACK);
    const auto echoed = error == Error::MISSING ? 0 : error == Error::OLD ? stamp + 12000001 : receipt.end_ns;
    const auto vote = error == Error::EARLY ? receipt.end_ns : now + (error == Error::FUTURE);
    CHECK(send(&bytes, true, 0, 0, when + (error == Error::CHANGED), vote, echoed) && !receipt.end_ns);
    if (error == Error::REPEAT) {
      CHECK(router.state() == State::READY && requests.back() == WRX_CMD_COMMIT_BASE + confirm_age);
      CHECK(send(&proposal, true, 0, 0, when, vote, echoed));
    }
    CHECK(std::count(requests.begin(), requests.end(), WRX_CMD_COMMIT_BASE + confirm_age) ==
          (error == Error::REPEAT || error == Error::LATE_ACK));
    fault();
  }

  // Run the same send-thread path as pandad. No publish after COMMIT,
  // no implicit consent, and no continuation after a local send failure.
  int publications = 0;
  bool delivered = true;
  uint64_t latency = 0;
  publish = [&](const WrxStageReceipt &r) {
    ++publications;
    MessageBuilder message;
    auto event = message.initEvent();
    event.setLogMonoTime(now);
    r.write(event.initWrxStageReceipt());
    const auto row = event.asReader().getWrxStageReceipt();
    CHECK(row.getCameraMonoTime() == stamp && row.getDecisionMonoTime() == stamp + 11000000);
    CHECK(row.getConfirmMonoTime() == r.confirm_ns && row.getSpiStartNs() == now - 1 && row.getSpiEndNs() == now);
    CHECK(row.getAgeUs() == (r.confirm_ns ? confirm_age : stage_age));
    receipt = r;
    now += latency;
    return delivered;
  };
  const auto published_confirmation = preliminary();
  CHECK(publications == 2);
  ++now;
  CHECK(send(&proposal, true, 0, 0, published_confirmation, now) && publications == 2);
  CHECK(requests.back() == WRX_CMD_COMMIT_BASE + confirm_age && router.receive({1, session, 6, 5}, ++now, true) == stamp);
  router.stop();
  for (bool after_stage : {false, true}) {
    for (bool fail : {false, true}) {
      delivered = true;
      latency = 0;
      start();
      if (after_stage) {
        CHECK(send(&proposal, true));
        now += 4000000;
      }
      delivered = !fail;
      latency = fail ? 0 : after_stage ? 1000000 : 8000000;
      CHECK(send(&proposal, true, 0, 0, after_stage ? now : 0));
      fault();
    }
  }
  publish = {};
  stage_age = 12000;

  // Only an authenticated short-slot receipt followed by a timely
  // application acknowledgement preserves the new camera binding.
  for (int i = 0; i < 20; ++i) {
    start();
    if (i != 1) CHECK(send(&proposal, true));
    const auto next = stamp + 18958395;
    now = next;
    WrxBatch batch{1, session, 6, 0, 5, 18958};
    if (i == 2) batch.selected_serial = 5;
    if (i == 3) batch.skipped_serial = 4;
    if (i == 4) batch.skipped_us = 17999;
    if (i == 5) batch.skipped_us = 19000;
    if (i == 6) ++batch.session;
    if (i == 7) ++batch.cameras;
    if (i == 8) ++batch.serial;
    uint64_t skipped = 1;
    CHECK(!router.receive(batch, next, i != 9, &skipped));
    if (i >= 1 && i <= 9) {
      CHECK(!skipped);
      fault();
      continue;
    }
    CHECK(skipped == stamp && router.state() == State::READY);
    now += 100000;
    if (i == 10) now = stamp + 20000000;
    if (i == 11) reject = WRX_CMD_SKIP;
    if (i == 12) router.receive({}, now, true);
    if (i == 13) CHECK(send(&proposal, true, 0, 0, now));
    if (i == 14) CHECK(send(&withdrawal, false));
    if (i == 15) CHECK(send(&proposal, true));
    auto skip = [&]() {
      MessageBuilder message;
      auto event = message.initEvent();
      event.setLogMonoTime(now);
      event.setValid(i != 16);
      event.initSendcan(0);
      auto command = event.initWrxCommand();
      command.setCameraMonoTime(stamp);
      command.setDecisionMonoTime(stamp + 11000000);
      command.setSkipMonoTime(next + (i == 17));
      if (i == 18) command.setData(kj::arrayPtr(proposal.data(), proposal.size()));
      CHECK(router.consume(event.asReader()));
    };
    skip();
    if (i == 0 || i == 19) {
      CHECK(router.state() == State::READY && requests.back() == WRX_CMD_SKIP);
      if (i == 0) {
        stamp = next;
        now = stamp + 12000000;
        CHECK(send(&proposal, true) && requests.back() == 11000);
        now = stamp + 19100000;
        CHECK(send(&proposal, true, 0, 0, now) && requests.back() == WRX_CMD_CONFIRM_BASE + 12000);
        const auto when = receipt.confirm_ns;
        now += 100000;
        CHECK(send(&proposal, true, 0, 0, when, now) && requests.back() == WRX_CMD_COMMIT_BASE + 19100);
        now = stamp + 20000000;
        CHECK(router.receive({1, session, 7, 6}, now, true) == stamp);
        router.stop();
      } else {
        skip();  // no duplicate
      }
    }
    fault();
    CHECK(std::count(requests.begin(), requests.end(), WRX_CMD_SKIP) == ((i == 0 || i == 11 || i == 19) ? 1 : 0));
  }

  // Timing can only adapt unarmed polling. The established session,
  // grants and proposal/receipt identities are unchanged.
  for (bool granted : {false, true}) {
    start(granted);
    WrxCanSchedule schedule;
    for (uint64_t serial = 6; serial <= 7; ++serial) {
      now += 20000000;
      CHECK(!router.receive({1, session, serial, 0, 0, 0, 5500}, now, true, nullptr, &schedule, now - 500000));
      const auto start_ns = now - 500000;
      const auto due = schedule.deadline(start_ns, now);
      CHECK(due == ((serial == 7 && !granted) ? start_ns + 9000000 : 0));
      CHECK(router.state() == State::READY && requests.size() == 1);
    }
    router.receive({1, session, 7, 0, 0, 0, 5500}, ++now, true, nullptr, &schedule);
    fault();
    CHECK(!schedule.deadline(now, now));
  }

  // A grant or fault between the second sample and the sleep cancels
  // the adjustment. Removing a grant cannot restart calibration.
  for (bool grant : {false, true}) {
    start(false);
    WrxCanSchedule schedule;
    for (uint64_t serial = 6; serial <= 7; ++serial) {
      now += 20000000;
      CHECK(!router.receive({1, session, serial, 0, 0, 0, 5500}, now, true, nullptr, &schedule, now - 500000));
    }
    CHECK(schedule.active());
    if (grant) {
      h.controls_allowed_sp_pkt = 1;
      CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
    } else {
      router.stop();
    }
    CHECK(!router.poll_deadline(schedule, now - 500000));
    CHECK(!schedule.active());
    if (grant) {
      now += 10000000;
      h.controls_allowed_sp_pkt = 0;
      CHECK(router.configure(true, true, cp.asReader(), h) == State::READY);
      for (uint64_t serial = 8; serial <= 9; ++serial) {
        now += 20000000;
        CHECK(!router.receive({1, session, serial, 0, 0, 0, 5500}, now, true, nullptr, &schedule, now - 500000));
        CHECK(!router.poll_deadline(schedule, now - 500000));
      }
    }
  }

  // Each error retires the session. Only an offroad reset permits a new OPEN.
  start(false);
  CHECK(send(&proposal, true) && requests.size() == 2);
  fault();
  start();
  CHECK(send(&proposal, false));
  fault();
  start();
  CHECK(send(&proposal, true, 0, 1));  // future publication
  fault();
  start();
  now = stamp + 20000000;
  CHECK(send(&proposal, true));  // timely decision, expired in transit
  fault();
  start();
  CHECK(send(&proposal, true, 1));  // private plus raw
  fault();
  start();
  CHECK(send(nullptr, true, 1));  // raw during a session
  fault();
  start();
  CHECK(send(&proposal, true) && send(nullptr, false));  // invalid without withdrawal
  fault();
  start();
  CHECK(send(&proposal, true));
  now += 2000000;
  dropped = 2;  // lost WITHDRAW and first CLOSE
  CHECK(send(&withdrawal, false));
  CHECK((requests == std::vector<uint32_t>{WRX_CMD_OPEN, 11000, WRX_CMD_WITHDRAW, WRX_CMD_CLOSE, WRX_CMD_CLOSE}));
  fault();
  start();
  CHECK(send(&proposal, true));
  dropped = 3;  // even the final disarm fails, no further requests
  CHECK(send(&withdrawal, false));
  CHECK(dropped == 0 && requests.size() == 5);
  fault();
  start();
  reject = 11000;
  CHECK(send(&proposal, true) && requests.size() == 3);
  fault();
  start();
  router.receive({1, session, 5}, now, true);  // stale serial
  fault();
  start();
  router.receive({}, now, false);
  fault();
  start();
  CHECK(router.configure(true, true, cp.asReader(), h, stamp) == State::FAULT);
  fault();
  start();
  // The earlier sample, not completion of a slow health read, starts the timeout.
  CHECK(router.configure(true, true, cp.asReader(), h, stamp + 1) == State::READY);
  now = stamp + 150000002;
  router.receive({}, now, true);
  fault();
  start();
  ++h.tx_buffer_overflow_pkt;
  CHECK(router.configure(true, true, cp.asReader(), h) == State::FAULT);
  fault();
  start();
  h.flags_pkt |= HEALTH_FLAG_HEARTBEAT_LOST;
  CHECK(router.configure(true, true, cp.asReader(), h) == State::FAULT);
  fault();
}

void test_wrx_can_schedule() {
  WrxCanSchedule s;
  uint64_t t = 5000000000ULL;
  // One hint, a skipped serial, an ordinary receipt, a stale age, and
  // an overlong bulk read must never move the next poll.
  for (auto [serial, age, read] : std::array<std::tuple<uint64_t, std::optional<uint32_t>, uint64_t>, 8>{{
       {1, 6500, 500000}, {3, 6500, 500000}, {4, {}, 500000}, {5, 6500, 500000},
       {6, 10000, 500000}, {7, 6500, 10000000}, {8, 2499, 500000}, {9, 6500, 500000}}}) {
    s.observe(42, serial, age, read);
    CHECK(!s.deadline(t, t + 600000));
    t += 20000000;
  }
  s.observe(42, 10, 6500, 500000);
  CHECK(s.deadline(t, t + 600000) == t + 9000000);
  t += 9000000;
  CHECK(s.deadline(t, t + 600000) == t + 10000000);
  t += 10000000;
  s.observe(42, 11, 2800, 500000);
  CHECK(s.deadline(t, t + 600000) == t + 9700000);
  t += 9700000;
  s.observe(42, 12, 2800, 500000);
  s.freeze();
  CHECK(s.deadline(t, t + 600000) == t + 10000000);
  t += 10000000;
  s.observe(42, 13, 9800, 500000);
  CHECK(s.deadline(t, t + 600000) == t + 10000000);
  t += 10000000;
  // An overrun cannot result in multiple catch-up reads.
  CHECK(s.deadline(t, t + 35000000) == t + 35000000);
  t += 35000000;
  CHECK(s.deadline(t, t + 100000) == t + 10000000);
  CHECK(!s.deadline(t, t - 1));
  CHECK(!s.deadline(UINT64_MAX, UINT64_MAX));

  // Repeated large values cannot move the long-term phase by a full
  // 100 Hz tick. Jitter shorter than a tick does not accumulate.
  t = 5000000000ULL;
  for (uint64_t serial = 1; serial <= 12; ++serial) {
    s.observe(7, serial, 9000, 500000);
    const auto due = s.deadline(t, t + 600000);
    CHECK(due == (serial == 1 ? 0 : t + (serial <= 6 ? 9000000 : 10000000)));
    t = due ? due : t + 10000000;
    CHECK(s.deadline(t, t + 600000) == (serial == 1 ? 0 : t + 10000000));
    t += 10000000;
  }
  s.freeze();
  for (uint64_t i = 0; i < 100; ++i) {
    CHECK(s.deadline(t + 1200000, t + 1800000) == t + 10000000);
    t += 10000000;
  }
}

void test_can_protocol() {
  test_wrx_can_schedule();
  test_wrx_router();
  test_wrx_command();
  PandaTest(1, cereal::PandaState::PandaType::CUATRO).test_wrx_receive();
  PandaTest(1, cereal::PandaState::PandaType::CUATRO).test_wrx_timing();
  PandaTest(1, cereal::PandaState::PandaType::CUATRO).test_wrx_delivery();
  test_wrx_probe();
  test_wrx_passive_phase();
  test_wrx_probe_cleanup();
  test_wrx_probe_metadata();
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
