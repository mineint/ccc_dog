#ifndef STM32_RC_SERIAL_HPP
#define STM32_RC_SERIAL_HPP

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace stm32_rc_ros
{

constexpr std::array<uint8_t, 2> kPacketHeader{0xAA, 0xAA};
constexpr std::array<uint8_t, 2> kPacketTail{0x55, 0x55};
constexpr size_t kPacketSize = 15;
constexpr size_t kBufferSize = 128;
constexpr size_t kChannelCount = 4;
constexpr size_t kSwitchCount = 6;
constexpr uint8_t kCommandHeader = 0xBC;
constexpr uint8_t kCommandTail = 0xAD;

struct RcPacket
{
    std::array<uint16_t, kChannelCount> channels{50, 50, 50, 50};
    std::array<uint8_t, kSwitchCount> switches{0, 1, 1, 0, 0, 0};
    std::vector<uint8_t> raw_packet;
    bool has_packet = false;
    std::chrono::steady_clock::time_point receive_time = std::chrono::steady_clock::time_point::min();
};

inline speed_t BaudToTermios(int baud)
{
    switch (baud)
    {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
        case 460800:
            return B460800;
        case 921600:
            return B921600;
        default:
            return B115200;
    }
}

inline float NormalizeChannel(uint16_t raw, double center, double range, bool invert)
{
    const double safe_range = std::max(1e-6, range);
    double value = (static_cast<double>(raw) - center) / safe_range;
    value = std::clamp(value, -1.0, 1.0);
    if (invert)
    {
        value = -value;
    }
    return static_cast<float>(value);
}

inline bool SwitchEquals(uint8_t value, int expected)
{
    return expected >= 0 && value == static_cast<uint8_t>(expected);
}

class Stm32RcSerial
{
public:
    Stm32RcSerial() = default;

    ~Stm32RcSerial()
    {
        this->Close();
    }

    bool Open(const std::string &device, int baud, std::string *error_message = nullptr)
    {
        this->Close();
        this->device_ = device;
        this->baud_ = baud;

        this->fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (this->fd_ < 0)
        {
            if (error_message)
            {
                *error_message = "Failed to open " + device + ": " + std::strerror(errno);
            }
            return false;
        }

        termios tty{};
        if (tcgetattr(this->fd_, &tty) != 0)
        {
            if (error_message)
            {
                *error_message = "tcgetattr failed: " + std::string(std::strerror(errno));
            }
            this->Close();
            return false;
        }

        const speed_t speed = BaudToTermios(baud);
        cfsetospeed(&tty, speed);
        cfsetispeed(&tty, speed);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_iflag &= ~IGNBRK;
        tty.c_lflag = 0;
        tty.c_oflag = 0;
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;

        if (tcsetattr(this->fd_, TCSANOW, &tty) != 0)
        {
            if (error_message)
            {
                *error_message = "tcsetattr failed: " + std::string(std::strerror(errno));
            }
            this->Close();
            return false;
        }

        this->recv_buf_.clear();
        this->latest_packet_ = RcPacket{};
        return true;
    }

    void Close()
    {
        if (this->fd_ >= 0)
        {
            ::close(this->fd_);
            this->fd_ = -1;
        }
        this->recv_buf_.clear();
    }

    bool IsOpen() const
    {
        return this->fd_ >= 0;
    }

    bool Poll(std::string *error_message = nullptr)
    {
        if (this->fd_ < 0)
        {
            return false;
        }

        bool got_new_packet = false;
        std::array<uint8_t, 64> chunk{};
        while (true)
        {
            const ssize_t read_size = ::read(this->fd_, chunk.data(), chunk.size());
            if (read_size > 0)
            {
                this->recv_buf_.insert(this->recv_buf_.end(), chunk.begin(), chunk.begin() + read_size);
                if (this->recv_buf_.size() > kBufferSize)
                {
                    this->recv_buf_.erase(this->recv_buf_.begin(), this->recv_buf_.end() - kPacketSize);
                }
                if (this->ParseBufferedPackets())
                {
                    got_new_packet = true;
                }
                continue;
            }

            if (read_size < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            {
                if (error_message)
                {
                    *error_message = "Serial read failed: " + std::string(std::strerror(errno));
                }
            }
            break;
        }
        return got_new_packet;
    }

    const RcPacket &latest_packet() const
    {
        return this->latest_packet_;
    }

    const std::string &device() const
    {
        return this->device_;
    }

    int baud() const
    {
        return this->baud_;
    }

    bool WriteCommand(
        uint8_t command_id,
        std::string *error_message = nullptr)
    {
        if (this->fd_ < 0)
        {
            if (error_message)
            {
                *error_message = "Serial device is not open";
            }
            return false;
        }

        std::vector<uint8_t> frame;
        frame.reserve(3);
        frame.push_back(kCommandHeader);
        frame.push_back(command_id);
        frame.push_back(kCommandTail);

        size_t bytes_written = 0;
        int retry_count = 0;
        while (bytes_written < frame.size())
        {
            const ssize_t write_size = ::write(
                this->fd_,
                frame.data() + bytes_written,
                frame.size() - bytes_written);
            if (write_size > 0)
            {
                bytes_written += static_cast<size_t>(write_size);
                retry_count = 0;
                continue;
            }

            if (write_size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            {
                if (++retry_count > 20)
                {
                    if (error_message)
                    {
                        *error_message = "Serial write timed out";
                    }
                    return false;
                }
                ::usleep(1000);
                continue;
            }

            if (error_message)
            {
                *error_message = "Serial write failed: " + std::string(std::strerror(errno));
            }
            return false;
        }

        return true;
    }

private:
    bool ParseBufferedPackets()
    {
        bool got_new_packet = false;
        while (this->recv_buf_.size() >= kPacketSize)
        {
            auto header_it = std::search(
                this->recv_buf_.begin(),
                this->recv_buf_.end(),
                kPacketHeader.begin(),
                kPacketHeader.end());
            if (header_it == this->recv_buf_.end())
            {
                this->recv_buf_.clear();
                return got_new_packet;
            }

            if (header_it != this->recv_buf_.begin())
            {
                this->recv_buf_.erase(this->recv_buf_.begin(), header_it);
            }

            if (this->recv_buf_.size() < kPacketSize)
            {
                return got_new_packet;
            }

            if (this->recv_buf_[kPacketSize - 2] == kPacketTail[0] &&
                this->recv_buf_[kPacketSize - 1] == kPacketTail[1])
            {
                this->latest_packet_.raw_packet.assign(
                    this->recv_buf_.begin(),
                    this->recv_buf_.begin() + kPacketSize);
                this->latest_packet_.channels = {
                    this->recv_buf_[3],
                    this->recv_buf_[4],
                    this->recv_buf_[5],
                    this->recv_buf_[6]};
                this->latest_packet_.switches = {
                    this->recv_buf_[7],
                    this->recv_buf_[8],
                    this->recv_buf_[9],
                    this->recv_buf_[10],
                    this->recv_buf_[11],
                    this->recv_buf_[12]};
                this->latest_packet_.has_packet = true;
                this->latest_packet_.receive_time = std::chrono::steady_clock::now();
                got_new_packet = true;

                this->recv_buf_.erase(this->recv_buf_.begin(), this->recv_buf_.begin() + kPacketSize);
            }
            else
            {
                this->recv_buf_.erase(this->recv_buf_.begin());
            }
        }
        return got_new_packet;
    }

    int fd_ = -1;
    int baud_ = 115200;
    std::string device_;
    std::vector<uint8_t> recv_buf_;
    RcPacket latest_packet_;
};

} // namespace stm32_rc_ros

#endif // STM32_RC_SERIAL_HPP
