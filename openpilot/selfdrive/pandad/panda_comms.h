#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "panda/board/wrx_command.h"
#include "panda/board/wrx_observation.h"


#define TIMEOUT 0
#define SPI_BUF_SIZE 4096


class PandaSpiHandle {
public:
  std::string hw_serial;

  PandaSpiHandle(std::string serial);
  ~PandaSpiHandle();

  int control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int timeout=TIMEOUT);
  int control_read(uint8_t request, uint16_t param1, uint16_t param2, unsigned char *data, uint16_t length, unsigned int timeout=TIMEOUT, bool once=false);
  int bulk_write(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout=TIMEOUT);
  int bulk_read(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout=TIMEOUT, bool *retried=nullptr);
  // nullopt skips a busy SPI bus, false indicates a failed transfer.
  std::optional<bool> observe(wrx_obs_wire_t request, wrx_obs_wire_t &reply);
  void cleanup();

  static std::vector<std::string> list();

private:
  friend class WrxCommandClient;
  friend class Panda;
  enum class ReplyWait { NORMAL, OBSERVATION, SAFETY_SETUP };
  bool control_write_once(uint8_t request, uint16_t param1, uint16_t param2, ReplyWait wait = ReplyWait::NORMAL);
  bool command(wrx_cmd_wire_t request, wrx_cmd_wire_t &reply, uint64_t expires_ns);

  int spi_fd = -1;
  uint8_t tx_buf[SPI_BUF_SIZE];
  uint8_t rx_buf[SPI_BUF_SIZE];
  inline static std::recursive_timed_mutex hw_lock;

  struct __attribute__((packed)) spi_header {
    uint8_t endpoint;
    uint32_t id;
    uint16_t tx_len;
    uint16_t rx_len;
  };
  struct __attribute__((packed)) spi_resp_header {
    uint8_t status;
    uint32_t id;
    uint16_t len;
  };

  int spi_transfer(uint8_t endpoint, uint32_t id, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, double deadline, bool once=false, bool *retried=nullptr,
                   ReplyWait wait = ReplyWait::NORMAL);
  int spi_transfer_retry(uint8_t endpoint, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, unsigned int timeout, bool *retried=nullptr);
  int lltransfer(struct spi_ioc_transfer &t, bool once, bool *retried);

  spi_header header;
  uint32_t xfer_count = 0;
};
