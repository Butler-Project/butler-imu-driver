#pragma once

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>

// Protocol constants matching the embedded side
constexpr uint8_t SYNC_BYTE_1 = 0xAA;
constexpr uint8_t SYNC_BYTE_2 = 0xBB;
constexpr uint8_t PACKET_TYPE_IMU = 0x01;
constexpr uint8_t PACKET_TYPE_LOG = 0x02;
constexpr uint8_t PACKET_TYPE_STATUS = 0x03;

struct __attribute__((packed)) ImuData {
  float ax, ay, az;
  float gx, gy, gz;
  uint32_t timestamp;
};

class SerialReader {
public:
  using LogCallback = std::function<void(const std::string&)>;
  using StatusCallback = std::function<void(const std::vector<uint8_t>&)>;

  SerialReader(const std::string &port, int baudRate = 115200) {
    // Open with O_NONBLOCK to prevent blocking on wait for DCD line
    fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("Error opening serial port: " + port);
    }
    configurePort(baudRate);

    // Turn off O_NONBLOCK so we can use VTIME/VMIN
    int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
  }

  ~SerialReader() {
    if (fd_ >= 0)
      close(fd_);
  }

  void setLogCallback(LogCallback cb) { log_callback_ = cb; }
  void setStatusCallback(StatusCallback cb) { status_callback_ = cb; }

  bool readImuPacket(ImuData &outData) {
    while (true) {
      maybeEmitDiagnostics();

      // Read until we have at least a header (4 bytes)
      while (buffer_.size() < 4) {
        if (!readChunk())
          return false;
      }

      // Sync check
      if (buffer_[0] != SYNC_BYTE_1 || buffer_[1] != SYNC_BYTE_2) {
        ++sync_fail_count_;
        buffer_.erase(buffer_.begin());
        continue;
      }

      uint8_t type = buffer_[2];
      uint8_t length = buffer_[3];
      size_t totalLen = 4 + length + 1; // Header + Payload + Checksum

      while (buffer_.size() < totalLen) {
        if (!readChunk())
          return false;
      }

      // Verify checksum
      uint8_t receivedChecksum = buffer_[totalLen - 1];
      uint8_t calculatedChecksum = type ^ length;
      for (int i = 0; i < length; ++i) {
        calculatedChecksum ^= buffer_[4 + i];
      }

      if (calculatedChecksum != receivedChecksum) {
        ++checksum_fail_count_;
        buffer_.erase(buffer_.begin());
        continue;
      }

      // Process payload
      bool isImu = false;
      if (type == PACKET_TYPE_IMU && length == sizeof(ImuData)) {
        std::memcpy(&outData, buffer_.data() + 4, sizeof(ImuData));
        isImu = true;
        ++imu_packet_count_;
      } else if (type == PACKET_TYPE_LOG) {
        std::string logMsg(buffer_.begin() + 4, buffer_.begin() + 4 + length);
        if (log_callback_) {
          log_callback_(logMsg);
        }
      } else if (type == PACKET_TYPE_STATUS) {
        std::vector<uint8_t> statusData(buffer_.begin() + 4, buffer_.begin() + 4 + length);
        if (status_callback_) {
          status_callback_(statusData);
        }
      }

      // Remove processed packet
      buffer_.erase(buffer_.begin(), buffer_.begin() + totalLen);

      if (isImu)
        return true;
    }
  }

private:
  int fd_;
  std::vector<uint8_t> buffer_;
  LogCallback log_callback_;
  StatusCallback status_callback_;
  size_t bytes_read_count_ = 0;
  size_t read_timeout_count_ = 0;
  size_t read_error_count_ = 0;
  size_t sync_fail_count_ = 0;
  size_t checksum_fail_count_ = 0;
  size_t imu_packet_count_ = 0;
  std::chrono::steady_clock::time_point last_diag_time_ = std::chrono::steady_clock::now();

  void configurePort(int baudRate) {
    struct termios tty;
    if (tcgetattr(fd_, &tty) != 0) {
      throw std::runtime_error("Error from tcgetattr");
    }

    // Set baud rate
    speed_t baud;
    switch (baudRate) {
      case 9600: baud = B9600; break;
      case 19200: baud = B19200; break;
      case 38400: baud = B38400; break;
      case 57600: baud = B57600; break;
      case 115200: baud = B115200; break;
      case 230400: baud = B230400; break;
      case 460800: baud = B460800; break;
      case 921600: baud = B921600; break;
      default: baud = B115200; break;
    }
    cfsetospeed(&tty, baud);
    cfsetispeed(&tty, baud);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8-bit chars
    tty.c_iflag &= ~IGNBRK;                     // disable break processing
    tty.c_lflag = 0;     // no signaling chars, no echo, no canonical processing
    tty.c_oflag = 0;     // no remapping, no delays
    tty.c_cc[VMIN] = 0;  // read doesn't block
    tty.c_cc[VTIME] = 1; // 0.1 seconds read timeout

    tty.c_iflag &= ~(IXON | IXOFF | IXANY); // shut off xon/xoff ctrl

    tty.c_cflag |= (CLOCAL | CREAD);   // ignore modem controls, enable reading
    tty.c_cflag &= ~(PARENB | PARODD); // shut off parity
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      throw std::runtime_error("Error from tcsetattr");
    }
  }

  bool readChunk() {
    uint8_t tempBuf[256];
    int n = read(fd_, tempBuf, sizeof(tempBuf));
    if (n > 0) {
      buffer_.insert(buffer_.end(), tempBuf, tempBuf + n);
      bytes_read_count_ += static_cast<size_t>(n);
      return true;
    }

    if (n == 0) {
      ++read_timeout_count_;
      return false;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      ++read_timeout_count_;
      return false;
    }

    ++read_error_count_;
    if (log_callback_) {
      std::ostringstream oss;
      oss << "[SERIAL] read() error errno=" << errno << " (" << std::strerror(errno) << ")";
      log_callback_(oss.str());
    }
    return false;
  }

  void maybeEmitDiagnostics() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_diag_time_);
    if (elapsed.count() < 5) {
      return;
    }

    last_diag_time_ = now;

    if (log_callback_) {
      std::ostringstream oss;
      oss << "[SERIAL] diag bytes=" << bytes_read_count_
          << " imu_packets=" << imu_packet_count_
          << " sync_fail=" << sync_fail_count_
          << " checksum_fail=" << checksum_fail_count_
          << " timeouts=" << read_timeout_count_
          << " read_errors=" << read_error_count_
          << " buffer=" << buffer_.size();
      log_callback_(oss.str());
    }
  }
};
