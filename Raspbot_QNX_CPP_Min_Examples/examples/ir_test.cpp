#include "qnx_gpio.hpp"

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

namespace {

constexpr unsigned kIrGpio = 16;  // Physical header pin 36.
constexpr int kIrEvent = 1;
volatile std::sig_atomic_t shutdown_requested = 0;

void request_shutdown(int) {
    shutdown_requested = 1;
}

bool send_motor(int fd, bool stop, unsigned left = 0, unsigned right = 0) {
    constexpr std::uint8_t kPwm = 150;
    struct Packet {
        i2c_send_t header;
        std::uint8_t data[5];
    } packet{};
    packet.header.slave.addr = 0x16;
    packet.header.slave.fmt = I2C_ADDRFMT_7BIT;
    packet.header.stop = 1;
    packet.header.len = stop ? 2 : 5;
    packet.data[0] = stop ? 0x02 : 0x01;
    if (!stop) {
        packet.data[1] = static_cast<std::uint8_t>(left);
        packet.data[2] = kPwm;
        packet.data[3] = static_cast<std::uint8_t>(right);
        packet.data[4] = kPwm;
    }
    const int status = devctl(fd, DCMD_I2C_SEND, &packet,
                              sizeof(packet.header) + packet.header.len, nullptr);
    if (status != EOK) {
        errno = status;
        std::perror(stop ? "motor stop" : "motor drive");
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    const bool motor_mode = argc == 6;
    if (argc != 1 && !motor_mode) {
        std::fprintf(stderr, "Usage: %s [forward back left right stop]\n", argv[0]);
        return 1;
    }
    unsigned keys[5]{};
    for (int i = 1; i < argc; ++i) {
        char* end = nullptr;
        const auto key = std::strtoul(argv[i], &end, 16);
        if (end == argv[i] || *end != '\0' || key > 0xff) {
            std::fprintf(stderr, "Invalid hex button code: %s\n", argv[i]);
            return 1;
        }
        for (int j = 0; j < i - 1; ++j) {
            if (keys[j] == key) {
                std::fprintf(stderr, "Duplicate button code: %s\n", argv[i]);
                return 1;
            }
        }
        keys[i - 1] = static_cast<unsigned>(key);
    }
    const int channel = ChannelCreate(_NTO_CHF_PRIVATE);
    if (channel == -1) {
        std::perror("ChannelCreate");
        return 1;
    }

    const int connection = ConnectAttach(0, 0, channel, _NTO_SIDE_CHANNEL, 0);
    if (connection == -1) {
        std::perror("ConnectAttach");
        return 1;
    }

    qnx_gpio::Client gpio;
    if (!gpio.is_open()) {
        std::perror("open /dev/gpio/msg");
        return 1;
    }
    if (!gpio.setup_with_pull(kIrGpio, qnx_gpio::Direction::input, qnx_gpio::Pull::up) ||
        !gpio.add_edge_event(kIrGpio, connection, qnx_gpio::Edge::falling, kIrEvent)) {
        std::perror("initialize IR GPIO16");
        return 1;
    }

    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    int motor_fd = -1;
    if (motor_mode) {
        struct sigaction action{};
        action.sa_handler = request_shutdown;
        sigemptyset(&action.sa_mask);
        if (sigaction(SIGINT, &action, nullptr) == -1 ||
            sigaction(SIGTERM, &action, nullptr) == -1) {
            std::perror("sigaction");
            return 1;
        }
        motor_fd = open("/dev/i2c1", O_RDWR);
        if (motor_fd == -1) {
            std::perror("open /dev/i2c1");
            return 1;
        }
        if (!send_motor(motor_fd, true)) {
            return 1;
        }
        std::puts("Motor mode: keep wheels off the floor. Each move lasts up to 0.3 s.");
    }
    std::puts("Waiting for IR buttons on GPIO16 (pin 36). Ctrl+C to exit.");
    std::int64_t previous_us = 0;
    std::uint32_t frame = 0;
    unsigned bit = 32;

    while (!shutdown_requested) {
        _pulse pulse{};
        if (MsgReceivePulse(channel, &pulse, sizeof(pulse), nullptr) == -1) {
            if (errno == EINTR) {
                continue;
            }
            std::perror("receive GPIO pulse");
            return 1;
        }
        if (pulse.code != _PULSE_CODE_MINAVAIL || pulse.value.sival_int != kIrEvent) {
            continue;
        }

        timespec now{};
        if (clock_gettime(CLOCK_MONOTONIC, &now) == -1) {
            std::perror("clock_gettime");
            return 1;
        }
        const auto now_us = static_cast<std::int64_t>(now.tv_sec) * 1'000'000 +
                            now.tv_nsec / 1'000;
        const auto interval = now_us - previous_us;
        previous_us = now_us;

        // NEC falling edges are 13.5 ms apart at the leader, then
        // about 1.125 ms for a zero or 2.25 ms for a one.
        if (interval > 25'000) {
            std::puts("IR signal detected");
            bit = 32;
        } else if (interval >= 12'000 && interval <= 15'000) {
            frame = 0;
            bit = 0;
        } else if (bit < 32) {
            if (interval < 750 || interval > 2'850) {
                bit = 32;
                continue;
            }
            if (interval >= 1'650) {
                frame |= std::uint32_t{1} << bit;
            }
            ++bit;
            if (bit == 32) {
                const unsigned key = (frame >> 16) & 0xff;
                const unsigned inverse = frame >> 24;
                if ((key ^ inverse) == 0xff) {
                    std::printf("NEC address=0x%04X button=0x%02X\n",
                                static_cast<unsigned>(frame & 0xffff), key);
                    if (!motor_mode || shutdown_requested) {
                        continue;
                    }
                    if (key == keys[4]) {
                        if (!send_motor(motor_fd, true)) {
                            return 1;
                        }
                        continue;
                    }
                    constexpr unsigned directions[][2] = {{1, 1}, {0, 0}, {0, 1}, {1, 0}};
                    for (unsigned action = 0; action < 4; ++action) {
                        if (key != keys[action]) {
                            continue;
                        }
                        const bool started = send_motor(motor_fd, false,
                                                        directions[action][0], directions[action][1]);
                        if (started && !shutdown_requested) {
                            const timespec duration{0, 300'000'000L};
                            (void)nanosleep(&duration, nullptr);
                        }
                        const bool stopped = send_motor(motor_fd, true);
                        if (!started || !stopped) {
                            return 1;
                        }
                        break;
                    }
                }
            }
        }
    }
    return 0;
}
