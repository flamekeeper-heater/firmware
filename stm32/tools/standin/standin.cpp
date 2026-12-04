// The safety MCU stand-in. It runs the safety core (stm32/core/) and the heater model of the host
// tests on a computer in real time, and sends the link's bytes on a serial port. Connect an ESP32
// dev board that runs a Flamekeeper build, with its link UART on that port's pins. The ESP32 then
// talks to a heater as on the board: you can set it up, pair it, start it and stop it, with only
// USB connected.
//
//   standin PORT [--ambient C] [--supply V] [--quiet]
//
// PORT: the dev board's USB serial bridge, wired to the ESP32's UART0 (esp32/flamekeeper-c6-dev.yaml).
// Every 5 s it prints a line: the burn state, the exchanger, the fan, the pump, the glow plug and
// the link's byte counts. Ctrl-C stops it; the ESP32 then sees that its safety MCU does not answer.
// When the port goes away (the board unplugged), the core continues to run. The stand-in opens the
// port again as soon as it is back, as for a board whose ESP32 restarted: the dead-man stopped any
// run in progress.
//
// Not covered: the safety MCU's own update (the ROM bootloader is not here), the board's analog
// front end (the readings come from the model), and the MCU's saved pages (each start is a power-on
// with the default parameters).
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../tests/core_rig.h"

// The bench of the host tests (core_rig.h, healthy, every fault off), with the ESP32 on the serial
// port instead of the link client in the same program.
struct Standin : HeaterBench<Standin> {
  explicit Standin(double ambient_c, double supply_v) {
    heater_model_init(&m, ambient_c);
    m.supply_cv = uint16_t(supply_v * 100 + 0.5);
    board_c10 = int16_t(ambient_c * 10 + 10);  // the board a little above the air
    mcu_reset(LINK_RESET_POWER_ON);
  }
  void pass_out(const burn_inputs &in) { (void) in; }  // no link client here: the port is the ESP32
};

static volatile sig_atomic_t stop_asked = 0;
static void on_signal(int) { stop_asked = 1; }

static uint64_t mono_ms() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return uint64_t(ts.tv_sec) * 1000u + uint64_t(ts.tv_nsec) / 1000000u;
}

static int open_port(const char *path) {
  int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0)
    return -1;
  // A dev board's bridge drives EN and BOOT from RTS and DTR (its auto-reset circuit). Both lines
  // are held at the same level, so EN and BOOT do not move.
  int lines = TIOCM_DTR | TIOCM_RTS;
  ioctl(fd, TIOCMBIC, &lines);
  termios t;
  if (tcgetattr(fd, &t) != 0) {
    close(fd);
    return -1;
  }
  cfmakeraw(&t);
  cfsetispeed(&t, B115200);
  cfsetospeed(&t, B115200);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CRTSCTS | HUPCL);
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    close(fd);
    return -1;
  }
  tcflush(fd, TCIOFLUSH);
  return fd;
}

// The port failed (unplugged): close it, and open it again when it is back. Returns -1.
static int lost_port(int fd, const char *path) {
  std::printf("standin: %s: %s; waiting for it to come back\n", path, std::strerror(errno));
  std::fflush(stdout);
  close(fd);
  return -1;
}

static const char *state_name(uint8_t st) {
  static const char *const names[] = {"?", "off", "starting", "heating", "fan only", "stopping", "cooling", "priming"};
  return st < sizeof(names) / sizeof(names[0]) ? names[st] : "?";
}

int main(int argc, char **argv) {
  const char *port = nullptr;
  double ambient = 15, supply = 12.6;
  bool quiet = false;
  for (int i = 1; i < argc; i++) {
    if (!std::strcmp(argv[i], "--ambient") && i + 1 < argc)
      ambient = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--supply") && i + 1 < argc)
      supply = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--quiet"))
      quiet = true;
    else if (argv[i][0] != '-' && !port)
      port = argv[i];
    else {
      std::fprintf(stderr, "usage: %s PORT [--ambient C] [--supply V] [--quiet]\n", argv[0]);
      return 2;
    }
  }
  if (!port) {
    std::fprintf(stderr, "usage: %s PORT [--ambient C] [--supply V] [--quiet]\n", argv[0]);
    return 2;
  }
  int fd = open_port(port);
  if (fd < 0)
    std::printf("standin: %s: %s; waiting for it\n", port, std::strerror(errno));
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  static Standin b(ambient, supply);  // static: the core's state is large
  const uint64_t t0 = mono_ms();
  uint64_t rx = 0, tx = 0;
  uint32_t next_line = 0, late_passes = 0, next_open = 0;
  std::printf("standin: the safety MCU on %s (ambient %.1f C, supply %.1f V)\n", port, ambient, supply);
  std::fflush(stdout);

  while (!stop_asked) {
    // Run the core's passes up to the wall clock (more than one when this program was delayed).
    const uint64_t wall = mono_ms() - t0;
    if (wall > uint64_t(b.now) + 10 * TICK)
      late_passes++;
    while (uint64_t(b.now) + TICK <= wall)
      b.pass();

    // The port is gone: the core continues to run (its link dead-man sees a silent ESP32). The
    // stand-in tries the port again each second.
    if (fd < 0) {
      b.to_esp.clear();
      if (b.now >= next_open) {
        next_open = b.now + SEC;
        fd = open_port(port);
        if (fd >= 0) {
          std::printf("standin: %s is back\n", port);
          std::fflush(stdout);
        }
      }
    }
    // The ESP32's bytes in, the core's replies out.
    uint8_t buf[256];
    ssize_t n = 0;
    while (fd >= 0 && (n = read(fd, buf, sizeof(buf))) > 0) {
      rx += uint64_t(n);
      for (ssize_t i = 0; i < n; i++)
        b.to_mcu(buf[i]);
    }
    if (fd >= 0 && n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
      fd = lost_port(fd, port);
    while (fd >= 0 && !b.to_esp.empty()) {
      uint8_t out[256];
      size_t k = 0;
      while (k < sizeof(out) && !b.to_esp.empty()) {
        out[k++] = b.to_esp.front();
        b.to_esp.pop_front();
      }
      for (size_t off = 0; off < k;) {
        ssize_t w = write(fd, out + off, k - off);
        if (w > 0) {
          off += size_t(w);
          tx += uint64_t(w);
        } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
          fd = lost_port(fd, port);
          break;
        } else {
          tcdrain(fd);
        }
      }
    }

    if (!quiet && b.now >= next_line) {
      next_line = b.now + 5 * SEC;
      const uint8_t st = burn_state(&b.s.burn);
      std::printf("%7.1f s  %-9s hx %5.1f C  fan %4.0f rpm  pump %4.2f Hz  glow %3u W%s  link in %llu out %llu%s\n",
                  b.now / 1000.0, state_name(st), heater_model_hx(&b.m) / 10.0, b.m.fan_rpm,
                  b.s.burn.out.pump_cHz / 100.0, unsigned(b.s.burn.out.glow_w), b.m.lit ? "  lit" : "",
                  (unsigned long long) rx, (unsigned long long) tx,
                  late_passes ? "  (held up: passes ran late)" : "");
      std::fflush(stdout);
      late_passes = 0;
    }

    pollfd p = {fd, POLLIN, 0};
    poll(&p, fd >= 0 ? 1 : 0, 2);  // the next byte, or 2 ms
  }
  std::printf("standin: stopped after %.1f s\n", b.now / 1000.0);
  if (fd >= 0)
    close(fd);
  return 0;
}
