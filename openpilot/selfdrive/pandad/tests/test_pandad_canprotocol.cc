#include <climits>

#include "common/tests/native_test.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "selfdrive/pandad/pandad.h"

struct PandaTest : public Panda {
  PandaTest(int can_list_size, cereal::PandaState::PandaType hw_type);
  void test_can_send();
  void test_can_recv(uint32_t chunk_size = 0);
  void test_chunked_can_recv();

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

void test_can_protocol() {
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

void test_mads_heartbeat() {
  SubMaster sm({"selfdriveState", "selfdriveStateSP"});
  const uint64_t now = 1000000000ULL;
  MessageBuilder ordinary_msg, sp_msg;
  auto ordinary = ordinary_msg.initEvent();
  ordinary.setLogMonoTime(now);
  ordinary.initSelfdriveState().setEnabled(false);
  auto sp = sp_msg.initEvent();
  sp.setLogMonoTime(now);
  auto mads = sp.initSelfdriveStateSP().initMads();

  sm.update_msgs(now, {{"selfdriveState", ordinary.asReader()}});
  CHECK(!mads_engaged(sm, now));
  auto update = [&]() {
    sm.update_msgs(now, {{"selfdriveState", ordinary.asReader()}, {"selfdriveStateSP", sp.asReader()}});
    return mads_engaged(sm, now);
  };
  CHECK(!update());
  mads.setEnabled(true);
  mads.setActive(false);  // paused
  CHECK(update());
  mads.setActive(true);
  CHECK(update());
  CHECK(!mads_engaged(sm, now + 100000000ULL));
  sp.setLogMonoTime(now + 1);
  CHECK(!update());
  sp.setLogMonoTime(now);
  sp.setValid(false);
  CHECK(!update());
  sp.setValid(true);
  ordinary.setValid(false);
  CHECK(!update());
  ordinary.setValid(true);
  ordinary.getSelfdriveState().setEnabled(true);
  mads.setEnabled(false);
  CHECK(!update());
}

void test_panda_permissions() {
  for (bool ordinary : {false, true}) {
    for (bool independent : {false, true}) {
      health_t health{};
      health.flags_pkt = (ordinary ? HEALTH_FLAG_CONTROLS_ALLOWED : 0U) |
                         (independent ? HEALTH_FLAG_CONTROLS_ALLOWED_MADS : 0U);
      MessageBuilder msg;
      auto ps = msg.initEvent().initPandaStates(1)[0];
      fill_panda_state(ps, cereal::PandaState::PandaType::CUATRO, health);
      CHECK(ps.getControlsAllowed() == ordinary);
      CHECK(ps.getControlsAllowedLongitudinal() == ordinary);
      CHECK(ps.getControlsAllowedLateral() == (ordinary || independent));
      CHECK(ps.getControlsAllowedMads() == independent);
    }
  }
}

void test_wrx_tx_reporting() {
  const WrxTxStats sample{16, 6, 5, 3, 2, 1, 4, 1, 173};
  CHECK(sample.consistent());
  WrxTxStats invalid{};
  invalid.submitted = 1;
  CHECK(!invalid.consistent());
  invalid.pending = invalid.submitted = 2;
  CHECK(!invalid.consistent());
  WrxTxStats wrapped{};
  wrapped.sent = UINT32_MAX;
  wrapped.cancelled = 1;
  CHECK(wrapped.consistent());

  using Type = cereal::PandaState::PandaType;
  using Model = cereal::CarParams::SafetyModel;
  for (Type type : {Type::CUATRO, Type::RED_PANDA}) {
    for (Model model : {Model::SUBARU, Model::NO_OUTPUT}) {
      for (uint16_t param : {9, 25, 0x109, 0x209}) {
        health_t health{};
        health.safety_mode_pkt = static_cast<uint8_t>(model);
        health.safety_param_pkt = param;
        MessageBuilder msg;
        auto ps = msg.initEvent().initPeripheralState();
        ps.setPandaType(type);
        int reads = 0;
        log_wrx_tx(ps, health, [&](bool factory) {
          ++reads;
          return factory ? WrxTxStats{} : sample;
        });
        const bool eligible = type == Type::CUATRO && model == Model::SUBARU && (param == 0x109 || param == 0x209);
        CHECK(reads == (eligible ? 2 : 0));
        CHECK(ps.hasWrxHostTx() == eligible);
        CHECK(ps.hasWrxFactoryTx() == eligible);
        if (!eligible) continue;
        auto tx = ps.getWrxHostTx();
        CHECK(tx.getSubmitted() == 16 && tx.getCancelRequests() == 6 && tx.getSent() == 5);
        CHECK(tx.getCancelled() == 3 && tx.getSentDespiteCancel() == 2 && tx.getSentWithoutCancelFlag() == 1);
        CHECK(tx.getUnknown() == 4 && tx.getPending() == 1 && tx.getLastCancelObservationUs() == 173);
        CHECK(tx.getReadEndMonoTime() >= tx.getReadStartMonoTime());
        CHECK(ps.getWrxFactoryTx().getSubmitted() == 0);

        MessageBuilder partial;
        auto snapshot = partial.initEvent().initPeripheralState();
        snapshot.setPandaType(type);
        log_wrx_tx(snapshot, health, [&](bool factory) { return factory ? std::make_optional(sample) : std::nullopt; });
        CHECK(!snapshot.hasWrxHostTx() && snapshot.hasWrxFactoryTx());
        CHECK(snapshot.getWrxFactoryTx().getSent() == 5);
      }
    }
  }
}

int main() {
  return run_native_test([]() {
    test_can_protocol();
    test_mads_heartbeat();
    test_panda_permissions();
    test_wrx_tx_reporting();
  });
}
