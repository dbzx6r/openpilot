#include <sys/file.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <random>
#include <sstream>

#include "common/util.h"
#include "common/timing.h"
#include "common/swaglog.h"
#include "panda/board/comms_definitions.h"
#include "selfdrive/pandad/panda_comms.h"


// protocol, see panda/board/drivers/spi.h
#define SPI_SLAVE_READY 0x3CU
#define SPI_ACK 0xC3U
#define SPI_NACK 0x5AU
#define SPI_IDLE 0x00U  // underrun filler while waiting for the first response
#define SPI_POLL 0xFFU  // filler while reading the response, never a valid request

#define SPI_CRC_SIZE 4U
#define SPI_XFER_SIZE (SPI_BUF_SIZE - 0x40)  // bulk chunk size, leaves room for the protocol overhead
#define SPI_FIRST_READ_SIZE (1024 - sizeof(spi_resp_header) - SPI_CRC_SIZE)  // reads are usually small, start small


enum SpiError {
  NACK = -2,
  ACK_TIMEOUT = -3,
  SILENT = -4,
  BUSY = -5,
  INCOMPLETE = -6,
};

const unsigned int SPI_MIN_TIMEOUT = 100; // milliseconds
const double SPI_SILENT_TIMEOUT = 1000;  // milliseconds, longer than the slowest request takes on the panda
const std::string SPI_DEVICE = "/dev/spidev0.0";

class LockEx {
public:
  LockEx(int fd_, std::recursive_timed_mutex &m_, bool optional, double deadline, bool wait_file) : fd(fd_), m(m_) {
    if (optional) {
      // A short read in the other thread must not discard both a withdrawal
      // and its emergency CLOSE. Spend only the existing transfer budget
      // acquiring the locks, before submitting any bytes to the device.
      if (!m.try_lock()) {
        const double left = deadline - millis_since_boot();
        if (left <= 0 || !m.try_lock_for(std::chrono::duration<double, std::milli>(left))) return;
      }
      while (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        if (!wait_file || (errno != EWOULDBLOCK && errno != EINTR) || millis_since_boot() >= deadline) {
          m.unlock();
          return;
        }
        // A different process holds the file lock. Yield the CPU between
        // nonblocking probes. spi_transfer checks the deadline before TX.
        std::this_thread::sleep_for(std::chrono::microseconds(1));
      }
    } else {
      m.lock();
      flock(fd, LOCK_EX);
    }
    locked = true;
  }

  ~LockEx() {
    if (!locked) return;
    flock(fd, LOCK_UN);
    m.unlock();
  }

  bool locked = false;

private:
  int fd;
  std::recursive_timed_mutex &m;
};

#define SPILOG(fn, fmt, ...) do {  \
      fn(fmt, ## __VA_ARGS__);     \
      fn("  %d / 0x%x / %d / %d / tx: %s", \
         xfer_count, header.endpoint, header.tx_len, header.rx_len, \
         util::hexdump(tx_buf + sizeof(header), std::min((int)header.tx_len, 8)).c_str()); \
      } while (0)

PandaSpiHandle::PandaSpiHandle(std::string serial) {
  int ret;
  const int uid_len = 12;
  uint8_t uid[uid_len] = {0};

  uint32_t spi_mode = SPI_MODE_0;
  uint8_t spi_bits_per_word = 8;

  // 50MHz is the max of the 845. note that some older
  // revs of the comma three may not support this speed
  uint32_t spi_speed = 50000000;
  try {
    if (!util::file_exists(SPI_DEVICE)) {
      throw std::runtime_error("Error connecting to panda: SPI device not found");
    }

    spi_fd = open(SPI_DEVICE.c_str(), O_RDWR);
    if (spi_fd < 0) {
      LOGE("failed opening SPI device %d", spi_fd);
      throw std::runtime_error("Error connecting to panda: failed to open SPI device");
    }

    // SPI settings
    util::safe_ioctl(spi_fd, SPI_IOC_WR_MODE, &spi_mode, "failed setting SPI mode");
    util::safe_ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &spi_speed, "failed setting SPI speed");
    util::safe_ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &spi_bits_per_word, "failed setting SPI bits per word");

    // get hw UID/serial
    ret = control_read(0xc3, 0, 0, uid, uid_len, 500);
    if (ret == uid_len) {
      std::stringstream stream;
      for (int i = 0; i < uid_len; i++) {
        stream << std::hex << std::setw(2) << std::setfill('0') << int(uid[i]);
      }
      hw_serial = stream.str();
    } else {
      LOGD("failed to get serial %d", ret);
      throw std::runtime_error("Error connecting to panda: failed to get serial");
    }

    if (!serial.empty() && (serial != hw_serial)) {
      throw std::runtime_error("Error connecting to panda: serial mismatch");
    }

  } catch (...) {
    cleanup();
    throw;
  }
  return;
}

PandaSpiHandle::~PandaSpiHandle() {
  std::lock_guard lk(hw_lock);
  cleanup();
}

void PandaSpiHandle::cleanup() {
  if (spi_fd != -1) {
    close(spi_fd);
    spi_fd = -1;
  }
}



static uint32_t random_id();

int PandaSpiHandle::control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int timeout) {
  ControlPacket_t packet = {
    .request = request,
    .param1 = param1,
    .param2 = param2,
    .length = 0
  };
  return spi_transfer_retry(0, (uint8_t *) &packet, sizeof(packet), NULL, 0, timeout);
}

int PandaSpiHandle::control_read(uint8_t request, uint16_t param1, uint16_t param2, unsigned char *data, uint16_t length, unsigned int timeout, bool once) {
  ControlPacket_t packet = {
    .request = request,
    .param1 = param1,
    .param2 = param2,
    .length = length
  };
  if (once) {
    return spi_transfer(0, random_id(), reinterpret_cast<uint8_t *>(&packet), sizeof(packet), data, length,
                        millis_since_boot() + 1.0, true);
  }
  return spi_transfer_retry(0, (uint8_t *) &packet, sizeof(packet), data, length, timeout);
}

int PandaSpiHandle::bulk_write(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout) {
  // Endpoint 3 is a byte stream. Bound even a dense run of minimum-size
  // frames so a request can fit once the board resumes accepting writes.
  static_assert(SPI_CAN_WRITE_LIMIT <= SPI_XFER_SIZE);
  const int chunk = endpoint == 3 ? SPI_CAN_WRITE_LIMIT : SPI_XFER_SIZE;
  for (int pos = 0; pos < length; pos += chunk) {
    int ret = spi_transfer_retry(endpoint, data + pos, std::min(chunk, length - pos), NULL, 0, timeout);
    if (ret < 0) {
      return ret;
    }
  }
  return length;
}

int PandaSpiHandle::bulk_read(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout, bool *retried) {
  if (retried) *retried = false;
  int pos = 0;
  while (pos < length) {
    int to_read = std::min(pos == 0 ? (int)SPI_FIRST_READ_SIZE : SPI_XFER_SIZE, length - pos);
    int ret = spi_transfer_retry(endpoint, NULL, 0, data + pos, to_read, timeout, retried);
    if (ret < 0) {
      return ret;
    }
    pos += ret;
    if (ret < to_read) {
      break;
    }
  }
  return pos;
}

std::vector<std::string> PandaSpiHandle::list() {
  try {
    PandaSpiHandle sh("");
    return {sh.hw_serial};
  } catch (std::exception &e) {
    // no panda on SPI
  }
  return {};
}

// random, so it's never the same as another request the panda just handled, even from another client
static uint32_t random_id() {
  static thread_local std::mt19937 rng{std::random_device{}()};
  return rng();
}

std::optional<bool> PandaSpiHandle::observe(wrx_obs_wire_t request, wrx_obs_wire_t &reply) {
  // Send once within the usual 1 ms. Only a read-only interval check
  // can finish clocking out an already submitted reply in the next ms.
  const int ret = spi_transfer(WRX_OBS_ENDPOINT, random_id(), reinterpret_cast<uint8_t *>(&request), sizeof(request),
                               reinterpret_cast<uint8_t *>(&reply), sizeof(reply), millis_since_boot() + 1.0,
                               false, nullptr, request.kind == WRX_OBS_INTERVAL_CHECK ? ReplyWait::OBSERVATION : ReplyWait::NORMAL);
  if (ret == SpiError::BUSY) return std::nullopt;
  return ret == static_cast<int>(sizeof(reply));
}

bool PandaSpiHandle::control_write_once(uint8_t request, uint16_t param1, uint16_t param2, ReplyWait wait) {
  ControlPacket_t packet = {.request = request, .param1 = param1, .param2 = param2, .length = 0};
  const double start = millis_since_boot();
  const int ret = spi_transfer(0, random_id(), reinterpret_cast<uint8_t *>(&packet), sizeof(packet), nullptr, 0,
                               start + 1.0, true, nullptr, wait);
  if (wait == ReplyWait::SAFETY_SETUP) {
    LOGW("WRX safety setup SPI result=%d elapsed=%.3f ms", ret, millis_since_boot() - start);
  } else if (ret != 0 && request != 0xf3) {
    LOGE("WRX SPI configuration request 0x%x failed (%d)", request, ret);
  }
  return ret == 0;
}

bool PandaSpiHandle::command(wrx_cmd_wire_t request, wrx_cmd_wire_t &reply, uint64_t expires_ns) {
  // No bulk-write retries. A delayed request must not get a new ID or
  // a longer deadline, even if the SPI lock or the peer is unavailable.
  const double now = millis_since_boot();
  const double cutoff = expires_ns * 1e-6;
  // Only a final CLOSE after an unconfirmed disarm may use the remainder
  // of this camera slot to acquire the bus. No request gains extra TX time.
  const bool disarm = request.kind == WRX_CMD_CLOSE && expires_ns != UINT64_MAX;
  const double deadline = std::min(now + (disarm ? 10.0 : 1.0), cutoff);
  const int ret = spi_transfer(WRX_CMD_ENDPOINT, random_id(), reinterpret_cast<uint8_t *>(&request), sizeof(request),
                               reinterpret_cast<uint8_t *>(&reply), sizeof(reply), deadline);
  return ret == static_cast<int>(sizeof(reply));
}

// standard CRC-32, same as zlib's crc32()
static uint32_t crc32(const uint8_t *data, uint32_t len) {
  static const auto table = [] {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256; i++) {
      uint32_t c = i;
      for (int j = 0; j < 8; j++) {
        c = (c & 1) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
      }
      t[i] = c;
    }
    return t;
  }();

  uint32_t crc = 0xFFFFFFFFU;
  for (uint32_t i = 0; i < len; i++) {
    crc = table[(crc ^ data[i]) & 0xFFU] ^ (crc >> 8);
  }
  return crc ^ 0xFFFFFFFFU;
}

static void put_crc(uint8_t *data, uint32_t len) {
  uint32_t crc = crc32(data, len);
  memcpy(&data[len], &crc, sizeof(crc));
}

static bool check_crc(const uint8_t *data, uint32_t len) {
  uint32_t crc;
  memcpy(&crc, &data[len], sizeof(crc));
  return crc == crc32(data, len);
}


int PandaSpiHandle::spi_transfer_retry(uint8_t endpoint, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, unsigned int timeout, bool *retried) {
  // timeout of 0 means forever
  const double deadline = (timeout == 0) ? INFINITY : millis_since_boot() + std::max(timeout, SPI_MIN_TIMEOUT);

  // the id stays the same when we send the request again, so the panda never runs it twice
  uint32_t id = random_id();
  int ret;
  int nack_count = 0;
  while (true) {
    ret = spi_transfer(endpoint, id, tx_data, tx_len, rx_data, max_rx_len, deadline, false, retried);
    if (ret >= 0) {
      break;
    }

    // A repeated ID may return a cached packet with the original
    // dequeue age. Preserve this flag across every chunk of a bulk read.
    if (retried) *retried = true;
    if (ret == SpiError::NACK) {
      // the panda NACKs while its CAN TX buffers are full. that's not a comms
      // failure, so keep trying regardless of the timeout, without busy waiting.
      // a new id, since the panda would answer the same id with the same NACK
      id = random_id();
      nack_count += 1;
      if (nack_count > 3) {
        usleep(std::clamp(nack_count*10, 200, 2000));
      }
    } else if (ret == SpiError::SILENT) {
      // the panda went quiet. let go of the bus for a bit, someone else might need it
      LOGW("SPI: panda isn't responding");
      usleep(10000);
    } else if (millis_since_boot() > deadline) {
      break;
    }

    // give other threads a chance to run
    std::this_thread::yield();
  }

  if (ret < 0) {
    // spi_transfer released hw_lock. Another thread may already have
    // overwritten header, xfer_count and tx_buf.
    LOGE("SPI: endpoint 0x%x transfer failed with %d", endpoint, ret);
  }
  return ret;
}

int PandaSpiHandle::lltransfer(spi_ioc_transfer &t, bool once, bool *retried) {
  static const double err_prob = std::stod(util::getenv("SPI_ERR_PROB", "-1"));
  auto chance = [](double p) { return (static_cast<double>(rand()) / RAND_MAX) < p; };
  auto corrupt = [&](uint64_t buf) {
    for (uint32_t i = 0; i < t.len; i++) {
      if (chance(0.1)) ((uint8_t*)buf)[i] = (uint8_t)(rand() % 256);
    }
  };

  if (err_prob > 0 && chance(err_prob)) {
    printf("transfer len error\n");
    t.len = rand() % SPI_BUF_SIZE;
  }
  if (err_prob > 0 && chance(err_prob) && t.tx_buf == (uint64_t)tx_buf) {
    printf("corrupting TX\n");
    corrupt(t.tx_buf);
  }

  // An interrupted timed request or reply may already have been clocked.
  // The normal EINTR retry cannot prove that a second transfer is safe.
  int ret;
  do {
    ret = ::ioctl(spi_fd, SPI_IOC_MESSAGE(1), &t);
    if (ret == -1 && retried) *retried = true;
  } while (!once && ret == -1 && errno == EINTR);
  if (err_prob > 0 && chance(err_prob)) {
    printf("ioctl error\n");
    ret = -1;
  }

  if (err_prob > 0 && chance(err_prob)) {
    printf("corrupting RX\n");
    corrupt(t.rx_buf);
  }
  return ret;
}

// One request and its response. Resends until the panda got the request and we got its response,
// or the deadline. Every transfer either sees all of what the panda queued from its first byte, or
// nothing it can mistake for a response. Returns the response length, or a negative SpiError
int PandaSpiHandle::spi_transfer(uint8_t endpoint, uint32_t id, uint8_t *tx_data, uint16_t tx_len, uint8_t *rx_data, uint16_t max_rx_len, double deadline, bool once,
                                 bool *retried, ReplyWait wait) {
  static const auto poll = [] {
    std::array<uint8_t, SPI_BUF_SIZE> p;
    p.fill(SPI_POLL);
    return p;
  }();

  const bool command = once || endpoint == WRX_CMD_ENDPOINT;
  const bool exact = command || endpoint == WRX_OBS_ENDPOINT;
  LockEx lock(spi_fd, hw_lock, exact, command ? deadline : 0., command && endpoint != 0);
  if (!lock.locked) return SpiError::BUSY;
  if (command) deadline = std::min(deadline, millis_since_boot() + 1.0);

  const bool observation = endpoint == WRX_OBS_ENDPOINT;
  // SET_SAFETY_MODE reinitializes all CAN controllers before replying. Only
  // the initial checked Subaru mode change can use the normal SPI timeout
  // for its ACK. Keep the submission deadline and never repeat the write.
  const bool setup = once && endpoint == 0 && wait == ReplyWait::SAFETY_SETUP;
  const bool interval = observation && wait == ReplyWait::OBSERVATION && !command;
  const double poll_deadline = setup ? deadline - 1.0 + SPI_MIN_TIMEOUT : deadline + (interval ? 1.0 : 0.0);
  unsigned int polls = 0;
  auto timeout = [&](const char *phase) {
    if (observation) {
      SPILOG(LOGW, "WRX observer SPI timeout (%s, polls=%u, elapsed=%.3f ms)", phase, polls,
             1.0 + millis_since_boot() - deadline);
    }
    return SpiError::ACK_TIMEOUT;
  };

  // the response is always read in one transfer of rx_len
  const uint32_t rx_len = sizeof(spi_resp_header) + max_rx_len + SPI_CRC_SIZE;
  const uint32_t req_len = sizeof(header) + tx_len;
  assert(req_len + SPI_CRC_SIZE <= SPI_BUF_SIZE);
  assert(rx_len <= SPI_BUF_SIZE);

  xfer_count++;
  header = {
    .endpoint = endpoint,
    .id = id,
    .tx_len = tx_len,
    .rx_len = (uint16_t)rx_len,
  };

  auto xfer = [&](const uint8_t *tx, uint32_t len) {
    spi_ioc_transfer t = {.tx_buf = (uint64_t)tx, .rx_buf = (uint64_t)rx_buf, .len = len};
    int ret = lltransfer(t, exact, retried);
    if (retried && ret != static_cast<int>(len)) *retried = true;
    if (ret < 0) {
      SPILOG(LOGE, "SPI: transfer failed");
    }
    return ret;
  };

  // when the panda last showed it's there. while it's quiet, we let go of the bus
  double alive = millis_since_boot();
  while (true) {
    // send the request, until the panda was ready for it. it's rebuilt every time,
    // since SPI_ERR_PROB corrupts tx_buf
    memcpy(tx_buf, &header, sizeof(header));
    if (tx_data != NULL) {
      memcpy(tx_buf + sizeof(header), tx_data, tx_len);
    }
    put_crc(tx_buf, req_len);
    // a failed transfer is sent again like any other, keeping the bus, so nothing can run in between
    // A partial transfer can leave a previously valid header or checksum
    // in rx_buf. Abort the private exchange on either incomplete phase.
    if (exact && millis_since_boot() >= deadline) return timeout("before request");
    const int sent = xfer(tx_buf, req_len + SPI_CRC_SIZE);
    if (exact && sent != static_cast<int>(req_len + SPI_CRC_SIZE)) return SpiError::INCOMPLETE;
    if (sent >= 0 && rx_buf[0] == SPI_SLAVE_READY) {
      alive = millis_since_boot();
      // read until the response. if the panda is ready again, it never got the request
      do {
        // Poll completion can release an accepted COMMIT. Never begin
        // that poll after a stalled request has spent the host budget.
        if (exact && millis_since_boot() >= poll_deadline) return timeout("before poll");
        if (observation) ++polls;
        const int received = xfer(poll.data(), rx_len);
        if (exact && received != static_cast<int>(rx_len)) return SpiError::INCOMPLETE;
        if (exact && millis_since_boot() >= poll_deadline) return timeout("after poll");
        if (received < 0) {
          break;
        }
        if (rx_buf[0] == SPI_SLAVE_READY) {
          alive = millis_since_boot();
          break;
        }

        // a response that got cut off or corrupted isn't one, keep reading
        spi_resp_header resp;
        memcpy(&resp, rx_buf, sizeof(resp));
        const bool response = resp.status == SPI_ACK || resp.status == SPI_NACK;
        const bool valid = response && resp.len <= max_rx_len && check_crc(rx_buf, sizeof(resp) + resp.len);
        if (exact && response && !valid) return SpiError::INCOMPLETE;
        if (valid) {
          // otherwise it's the response to an old request, and we send ours again
          if (resp.id == header.id) {
            if (resp.status == SPI_NACK) {
              SPILOG(LOGD, "SPI: got NACK");
              return SpiError::NACK;
            }
            if (rx_data != NULL) {
              memcpy(rx_data, rx_buf + sizeof(resp), resp.len);
            }
            return resp.len;
          }
          alive = millis_since_boot();
          break;
        }
        // A passive check consumes a serial and the previous slot. A mode
        // change may already have taken effect. Only idle filler can wait.
        if ((observation || setup) && !std::all_of(rx_buf, rx_buf + rx_len, [](uint8_t b) { return b == SPI_IDLE; })) {
          return SpiError::INCOMPLETE;
        }
        // All-idle polls are an ordinary wait for this same response.
        // Discard timing after a damaged reply, even if a later poll succeeds.
        if (retried && !*retried && !std::all_of(rx_buf, rx_buf + rx_len, [](uint8_t b) { return b == SPI_IDLE; })) {
          *retried = true;
        }
      } while (millis_since_boot() < std::min(poll_deadline, alive + SPI_SILENT_TIMEOUT));
    }

    if (observation) return timeout(polls ? "missing matching response" : "request not ready");
    // Another submission of this ID may retrieve a cached reply.
    if (retried) *retried = true;
    // A command can poll for its own response but never resubmit.
    if (command) return SpiError::ACK_TIMEOUT;
    if (millis_since_boot() > deadline) {
      SPILOG(LOGW, "SPI: timed out");
      return SpiError::ACK_TIMEOUT;
    }
    if (millis_since_boot() > alive + SPI_SILENT_TIMEOUT) {
      return SpiError::SILENT;
    }
  }
}
