// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "relay.hpp"

#include <sys/signalfd.h>
#include <signal.h>
#include <unistd.h>

#include <iostream>
#include <system_error>

namespace relay
{
Fd::~Fd() {reset();}

void Fd::reset(int fd)
{
  if (fd_ >= 0) {close(fd_);}
  fd_ = fd;
}
}  // namespace relay

int main(int argc, char ** argv)
{
  std::string path, host;
  bool print_reservations = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {path = argv[++i];}
    else if (arg == "--host" && i + 1 < argc) {host = argv[++i];}
    else if (arg == "--print-reservations") {print_reservations = true;}
    else {
      std::cerr << "Usage: tf2_shm_relay --config robot.yaml --host NAME [--print-reservations]\n";
      return arg == "--help" ? 0 : 2;
    }
  }
  try {
    if (path.empty() || host.empty()) {throw std::invalid_argument("Supply --config and --host");}
    const auto config = relay::load(path);
    if (!config.hosts.count(host)) {throw std::invalid_argument("Unknown host: " + host);}
    if (print_reservations) {
      std::cout << relay::reservations(config, config.hosts.at(host)) << '\n';
      return 0;
    }
    // Consume shutdown signals in the socket loop, even when all rings are idle.
    sigset_t mask;
    sigemptyset(&mask);
    sigaddset(&mask, SIGTERM);
    sigaddset(&mask, SIGINT);
    if (sigprocmask(SIG_BLOCK, &mask, nullptr) < 0) {
      throw std::system_error(errno, std::generic_category(), "sigprocmask");
    }
    relay::Fd signals(signalfd(-1, &mask, SFD_CLOEXEC));
    if (signals.get() < 0) {throw std::system_error(errno, std::generic_category(), "signalfd");}
    relay::run(config, config.hosts.at(host), signals.get());
  } catch (const std::exception & e) {
    std::cerr << "tf2_shm_relay: " << e.what() << '\n';
    return 1;
  }
}
