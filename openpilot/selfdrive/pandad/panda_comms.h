#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>


#define TIMEOUT 0
#define SPI_BUF_SIZE 4096


// Read-only H7 validation request 0xa9. Both the H7 and Cuatro are little endian.
struct WrxTxStats {
  uint32_t submitted, cancel_requests, sent, cancelled, sent_despite_cancel;
  uint32_t sent_without_cancel_flag, unknown, pending, last_cancel_observation_us;

  bool consistent() const {
    return pending <= 1U && submitted == sent + cancelled + sent_despite_cancel + sent_without_cancel_flag + unknown + pending;
  }
};
static_assert(sizeof(WrxTxStats) == 36);

class PandaSpiHandle {
public:
  std::string hw_serial;

  PandaSpiHandle(std::string serial);
  ~PandaSpiHandle();
  std::optional<WrxTxStats> read_wrx_tx(bool factory);
  void send_wrx_angle(const uint8_t *data, bool cruise, uint64_t source_ns);

  int control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int timeout=TIMEOUT);
  int control_read(uint8_t request, uint16_t param1, uint16_t param2, unsigned char *data, uint16_t length, unsigned int timeout=TIMEOUT);
  int bulk_write(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout=TIMEOUT);
  int bulk_read(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout=TIMEOUT);
  void cleanup();

  static std::vector<std::string> list();

private:
  int spi_fd = -1;
  uint8_t tx_buf[SPI_BUF_SIZE];
  uint8_t rx_buf[SPI_BUF_SIZE];
  inline static std::recursive_mutex hw_lock;
  uint32_t wrx_read_id = 0;
  uint64_t wrx_read_ns = 0;
  uint64_t wrx_last_source_ns = 0;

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

  int spi_transfer(uint8_t endpoint, uint32_t id, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, double deadline);
  int spi_transfer_retry(uint8_t endpoint, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, unsigned int timeout);
  int lltransfer(struct spi_ioc_transfer &t);

  spi_header header;
  uint32_t xfer_count = 0;
};
