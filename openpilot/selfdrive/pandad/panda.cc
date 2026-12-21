#include "selfdrive/pandad/panda.h"

#include <unistd.h>

#include <algorithm>
#include <cassert>
#include <stdexcept>
#include <vector>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"
#include "common/util.h"

const bool PANDAD_MAXOUT = getenv("PANDAD_MAXOUT") != nullptr;

Panda::Panda(std::string serial) {
  handle = std::make_unique<PandaSpiHandle>(serial);
  LOGW("connected to %s over SPI", serial.c_str());

  hw_type = get_hw_type();
  can_reset_communications();
}

std::string Panda::hw_serial() {
  return handle->hw_serial;
}

std::vector<std::string> Panda::list() {
  return PandaSpiHandle::list();
}

bool Panda::set_safety_model(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param, bool once) {
  if (once) {
    using Wait = PandaSpiHandle::ReplyWait;
    const auto wait = safety_model == cereal::CarParams::SafetyModel::SUBARU ? Wait::SAFETY_SETUP : Wait::NORMAL;
    return handle->control_write_once(0xdc, (uint16_t)safety_model, safety_param, wait);
  }
  return handle->control_write(0xdc, (uint16_t)safety_model, safety_param) == 0;
}

bool Panda::set_alternative_experience(uint16_t alternative_experience, uint16_t safety_param_sp, bool once) {
  if (once) return handle->control_write_once(0xdf, alternative_experience, safety_param_sp);
  return handle->control_write(0xdf, alternative_experience, safety_param_sp) == 0;
}

std::string Panda::serial_read(int port_number, bool once) {
  std::string ret;
  char buffer[USBPACKET_MAX_SIZE] = {};

  while (true) {
    int bytes_read = handle->control_read(0xb6, port_number, 0, (unsigned char *)buffer, USBPACKET_MAX_SIZE, TIMEOUT, once);
    if (bytes_read <= 0) {
      break;
    }
    ret.append(buffer, bytes_read);
    if (once) break;
  }

  return ret;
}


cereal::PandaState::PandaType Panda::get_hw_type() {
  unsigned char hw_query[1] = {0};

  handle->control_read(0xc1, 0, 0, hw_query, 1);
  return (cereal::PandaState::PandaType)(hw_query[0]);
}

void Panda::set_fan_speed(uint16_t fan_speed) {
  handle->control_write(0xb1, fan_speed, 0);
}

uint16_t Panda::get_fan_speed() {
  uint16_t fan_speed_rpm = 0;
  handle->control_read(0xb2, 0, 0, (unsigned char*)&fan_speed_rpm, sizeof(fan_speed_rpm));
  return fan_speed_rpm;
}

void Panda::set_ir_pwr(uint16_t ir_pwr) {
  handle->control_write(0xb0, ir_pwr, 0);
}

std::optional<health_t> Panda::get_state() {
  health_t health {0};
  int err = handle->control_read(0xd2, 0, 0, (unsigned char*)&health, sizeof(health));
  return err == static_cast<int>(sizeof(health)) ? std::make_optional(health) : std::nullopt;
}

std::optional<can_health_t> Panda::get_can_state(uint16_t can_number) {
  can_health_t can_health {0};
  int err = handle->control_read(0xc2, can_number, 0, (unsigned char*)&can_health, sizeof(can_health));
  return err == static_cast<int>(sizeof(can_health)) ? std::make_optional(can_health) : std::nullopt;
}

void Panda::set_loopback(bool loopback) {
  handle->control_write(0xe5, loopback, 0);
}

std::optional<std::vector<uint8_t>> Panda::get_firmware_version() {
  std::vector<uint8_t> fw_sig_buf(128);
  int read_1 = handle->control_read(0xd3, 0, 0, &fw_sig_buf[0], 64);
  int read_2 = handle->control_read(0xd4, 0, 0, &fw_sig_buf[64], 64);
  return ((read_1 == 64) && (read_2 == 64)) ? std::make_optional(fw_sig_buf) : std::nullopt;
}


bool Panda::up_to_date() {
  if (auto fw_sig = get_firmware_version()) {
    for (auto fn : { "panda.bin.signed", "panda_h7.bin.signed" }) {
      auto content = util::read_file(std::string("../../../panda/board/obj/") + fn);
      if (content.size() >= fw_sig->size() &&
          memcmp(content.data() + content.size() - fw_sig->size(), fw_sig->data(), fw_sig->size()) == 0) {
        return true;
      }
    }
  }
  return false;
}

void Panda::set_power_saving(bool power_saving) {
  handle->control_write(0xe7, power_saving, 0);
}


bool Panda::send_heartbeat(bool engaged, bool engaged_mads, bool once) {
  if (once) return handle->control_write_once(0xf3, engaged, engaged_mads);
  return handle->control_write(0xf3, engaged, engaged_mads) == 0;
}


void Panda::set_can_fd_auto(uint16_t bus, bool enabled) {
  handle->control_write(0xe8, bus, enabled);
}


static uint8_t len_to_dlc(uint8_t len) {
  if (len <= 8) {
    return len;
  }
  if (len <= 24) {
    return 8 + ((len - 8) / 4) + ((len % 4) ? 1 : 0);
  } else {
    return 11 + (len / 16) + ((len % 16) ? 1 : 0);
  }
}

void Panda::pack_can_buffer(const capnp::List<cereal::CanData>::Reader &can_data_list,
                            std::function<void(uint8_t *, size_t)> write_func) {
  int32_t pos = 0;
  uint8_t send_buf[2 * USB_TX_SOFT_LIMIT];

  for (const auto &cmsg : can_data_list) {
    // check if the message is intended for this panda
    uint8_t bus = cmsg.getSrc();
    if (bus >= PANDA_BUS_OFFSET) {
      continue;
    }
    auto can_data = cmsg.getDat();
    uint8_t data_len_code = len_to_dlc(can_data.size());
    assert(can_data.size() <= 64);
    assert(can_data.size() == dlc_to_len[data_len_code]);

    can_header header = {};
    header.addr = cmsg.getAddress();
    header.extended = (cmsg.getAddress() >= 0x800) ? 1 : 0;
    header.data_len_code = data_len_code;
    header.bus = bus;
    header.checksum = 0;

    memcpy(&send_buf[pos], (uint8_t *)&header, sizeof(can_header));
    memcpy(&send_buf[pos + sizeof(can_header)], (uint8_t *)can_data.begin(), can_data.size());
    uint32_t msg_size = sizeof(can_header) + can_data.size();

    // set checksum
    ((can_header *) &send_buf[pos])->checksum = calculate_checksum(&send_buf[pos], msg_size);

    pos += msg_size;

    if (pos >= USB_TX_SOFT_LIMIT) {
      write_func(send_buf, pos);
      pos = 0;
    }
  }

  // send remaining packets
  if (pos > 0) write_func(send_buf, pos);
}

void Panda::can_send(const capnp::List<cereal::CanData>::Reader &can_data_list) {
  pack_can_buffer(can_data_list, [=](uint8_t* data, size_t size) {
    handle->bulk_write(3, data, size);
  });
}

bool Panda::can_receive(std::vector<can_frame>& out_vec, WrxBatch *batch, WrxDeliveryLog *log) {
  if (batch) *batch = {};
  if (log) *log = {};
  // Check if enough space left in buffer to store RECV_SIZE data
  assert(receive_buffer_size + RECV_SIZE <= sizeof(receive_buffer));

  const bool partial = receive_buffer_size != 0;
  bool retried = false;
  int recv = handle->bulk_read(0x81, &receive_buffer[receive_buffer_size], RECV_SIZE, TIMEOUT, &retried);

  if (PANDAD_MAXOUT && recv >= 0) {
    static uint8_t junk[RECV_SIZE];
    handle->bulk_read(0xab, junk, RECV_SIZE - recv);
  }

  bool ret = recv >= 0;
  if (recv > 0) {
    receive_buffer_size += recv;
    ret = unpack_can_buffer(receive_buffer, receive_buffer_size, out_vec, batch, log);
    // Preserve the original frame and all receipt validation. Do not
    // estimate camera phase from previously buffered or retried data.
    if (batch && (partial || receive_buffer_size || retried)) batch->camera_age_us.reset();
  }
  return ret;
}

void Panda::can_reset_communications() {
  handle->control_write(0xc0, 0, 0);
}

// Bus 7 is private to SPI. Decode the entire tag before exposing any
// metadata, even if the caller only wants the original CAN frames.
static bool unpack_wrx_tag(const uint8_t *payload, uint8_t len, WrxBatch &tag) {
  if (len != 24 && len != 32 && len != 48 && len != 64) return false;
  uint8_t sum = 0x24 + 1;
  for (int i = 1; i < 8; ++i) sum += payload[i];
  if (sum != payload[0] || (payload[1] & 0x10)) {
    // Preserve the original legacy frame without a usable receipt.
    return len == 24;
  }
  memcpy(&tag.session, payload + 8, sizeof(tag.session));
  memcpy(&tag.serial, payload + 16, sizeof(tag.serial));
  if (!tag.session || tag.session == UINT64_MAX || !tag.serial || tag.serial == UINT64_MAX) return false;
  if (len == 32) {
    memcpy(&tag.selected_serial, payload + 24, sizeof(tag.selected_serial));
    return tag.selected_serial && tag.selected_serial < tag.serial;
  }
  if (len == 48) {
    memcpy(&tag.skipped_serial, payload + 24, sizeof(tag.skipped_serial));
    memcpy(&tag.skipped_us, payload + 32, sizeof(tag.skipped_us));
    return tag.skipped_serial && tag.skipped_serial < tag.serial && tag.serial - tag.skipped_serial == 1 &&
           tag.skipped_us >= 18000U && tag.skipped_us < 19000U &&
           std::all_of(payload + 36, payload + 48, [](uint8_t b) { return b == 0; });
  }
  if (len == 64) {
    // A dequeue age is only a scheduling observation. It can never
    // stand in for selection or a skipped-camera acknowledgement.
    uint32_t magic, age;
    memcpy(&magic, payload + 24, sizeof(magic));
    memcpy(&age, payload + 28, sizeof(age));
    if (magic != WRX_TIMING_MAGIC || age >= 10000U ||
        !std::all_of(payload + 32, payload + 64, [](uint8_t b) { return b == 0; })) return false;
    tag.camera_age_us = age;
  }
  return true;
}

void WrxDeliveryLog::write(cereal::Event::Builder event, const WrxBatch &batch) const {
  if (!event.isCan() || !event.getValid()) return;
  if (batch.cameras == 1 && batch.session && batch.serial) event.setWrxCameraSerial(batch.serial);
  if (!record || duplicate || !record->sequence || !record->source_serial || record->counter > 15) return;

  auto out = event.initWrxDelivery();
  out.setSequence(record->sequence);
  out.setSourceSerial(record->source_serial);
  out.setSourceStampUs(record->source_stamp_us);
  out.setCameraStampUs(record->camera_stamp_us);
  out.setDecisionUs(record->decision_us);
  out.setStageUs(record->stage_us);
  out.setConfirmUs(record->confirm_us);
  out.setCommitUs(record->commit_us);
  out.setCommitDoneUs(record->commit_done_us);
  out.setAngleUs(record->angle_us);
  out.setTorqueUs(record->torque_us);
  out.setFlags(record->flags);
  out.setSubmitUs(record->submit_us);
  out.setCounter(record->counter);
}

bool Panda::unpack_can_buffer(uint8_t *data, uint32_t &size, std::vector<can_frame> &out_vec,
                              WrxBatch *batch, WrxDeliveryLog *log) {
  uint32_t pos = 0;
  bool valid = true;

  while (pos + sizeof(can_header) <= size) {
    can_header header;
    memcpy(&header, &data[pos], sizeof(can_header));

    const uint8_t data_len = dlc_to_len[header.data_len_code];
    if (pos + sizeof(can_header) + data_len > size) {
      // we don't have all the data for this message yet
      break;
    }

    if (calculate_checksum(&data[pos], sizeof(can_header) + data_len) != 0) {
      LOGE("Panda CAN checksum failed");
      size = 0;
      if (batch) batch->camera_age_us.reset();
      can_reset_communications();
      return false;
    }

    const bool decorated = header.bus == 7;
    const uint8_t *payload = &data[pos + sizeof(can_header)];
    if (decorated) {
      if (header.addr == WRX_TRACE_ADDR && !header.reserved && !header.rejected && !header.returned &&
          !header.extended && data_len == sizeof(wrx_delivery_wire_t)) {
        wrx_delivery_wire_t record;
        memcpy(&record, payload, sizeof(record));
        if (record.magic != WRX_TRACE_MAGIC) {
          valid = false;
        } else if (log) {
          // Strip every record. An ambiguous pair contributes no diagnostic,
          // and neither can change the camera tag or normal CAN frames.
          if (log->record) {
            log->duplicate = true;
          } else {
            log->record = record;
          }
        }
        pos += sizeof(can_header) + data_len;
        continue;
      }
      WrxBatch tag;
      if (header.addr != 0x124 || header.reserved || header.rejected || header.returned || header.extended ||
          !unpack_wrx_tag(payload, data_len, tag)) {
        valid = false;
        pos += sizeof(can_header) + data_len;
        continue;
      }
      header.bus = 2;
      if (batch && tag.session) {
        tag.cameras = batch->cameras;
        *batch = tag;
      }
    }
    if (batch && header.bus == 2 && header.addr == 0x124) {
      ++batch->cameras;
    }

    can_frame &canData = out_vec.emplace_back();
    canData.address = header.addr;
    canData.src = header.bus;
    if (header.rejected) {
      canData.src += CAN_REJECTED_BUS_OFFSET;
    }
    if (header.returned) {
      canData.src += CAN_RETURNED_BUS_OFFSET;
    }

    canData.dat.assign(reinterpret_cast<const char *>(payload), decorated ? 8 : data_len);

    pos += sizeof(can_header) + data_len;
  }

  // move the overflowing data to the beginning of the buffer for the next round
  memmove(data, &data[pos], size - pos);
  size -= pos;

  if (batch && (!valid || batch->cameras != 1)) batch->camera_age_us.reset();
  return valid;
}

uint8_t Panda::calculate_checksum(uint8_t *data, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= data[i];
  }
  return checksum;
}
