#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <time.h>
#include <unistd.h>

namespace {

constexpr const char* kI2cDevice = "/dev/i2c1";
constexpr unsigned kRaspbotAddress = 0x16;

// 0 또는 1. 두 값은 실차 모터 배선에 맞춰 각각 확인한다.
constexpr std::uint8_t kLeftForward = 0;
constexpr std::uint8_t kRightForward = 0;

// 장치 범위는 0~255. 50은 최초 확인을 위한 낮은 시험값이다.
constexpr std::uint8_t kTestPwm = 50;
constexpr long kRunNanoseconds = 500'000'000L;

bool i2c_send(int fd, const std::uint8_t* bytes, std::size_t count) {
    struct Packet {
        i2c_send_t header;
        std::uint8_t data[5];
    } packet{};

    if (count > sizeof(packet.data)) {
        errno = EINVAL;
        return false;
    }

    packet.header.slave.addr = kRaspbotAddress;
    packet.header.slave.fmt = I2C_ADDRFMT_7BIT;
    packet.header.len = static_cast<unsigned>(count);
    packet.header.stop = 1;
    std::memcpy(packet.data, bytes, count);

    return devctl(fd, DCMD_I2C_SEND, &packet,
                  sizeof(i2c_send_t) + count, nullptr) == EOK;
}

bool stop_motors(int fd) {
    const std::uint8_t command[] = {0x02, 0x00};
    return i2c_send(fd, command, sizeof(command));
}

class StopOnExit {
public:
    explicit StopOnExit(int fd) : fd_(fd) {}
    ~StopOnExit() {
        (void)stop_motors(fd_);
        (void)close(fd_);
    }

private:
    int fd_;
};

}  // namespace

int main() {
    const int fd = open(kI2cDevice, O_RDWR);
    if (fd < 0) {
        std::perror("open /dev/i2c1");
        return 1;
    }

    StopOnExit safety_stop(fd);
    if (!stop_motors(fd)) {
        std::perror("initial motor stop");
        return 1;
    }

    const std::uint8_t drive[] = {
        0x01, kLeftForward, kTestPwm, kRightForward, kTestPwm
    };

    std::puts("Wheels must be off the floor: low-speed test for 0.5 s");
    if (!i2c_send(fd, drive, sizeof(drive))) {
        std::perror("motor drive command");
        return 1;
    }

    timespec duration{0, kRunNanoseconds};
    (void)nanosleep(&duration, nullptr);

    if (!stop_motors(fd)) {
        std::perror("motor stop command");
        return 1;
    }

    std::puts("Motor test complete; stop command sent.");
    return 0;
}

