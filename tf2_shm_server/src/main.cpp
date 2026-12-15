// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "config.hpp"

#include <pthread.h>
#include <signal.h>

#include <cerrno>
#include <iostream>
#include <system_error>

namespace
{
void serve(const server::Config & config)
{
  // Block before constructing GraphWriter so its optional queue worker inherits
  // the mask. SIGINT and SIGTERM then unwind the owner on the main thread.
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  if (const int error = pthread_sigmask(SIG_BLOCK, &signals, nullptr)) {
    throw std::system_error(error, std::generic_category(), "pthread_sigmask");
  }

  tf2_shm::GraphWriter owner(config.options);
  config.model.apply(owner);
  owner.heartbeat();
  std::cout << "Ready " << tf2_shm::namespace_base(config.options)
            << " static=" << owner.stats().static_frames
            << " direct=" << config.options.direct_writers.size()
            << " queues=" << config.options.transform_writers.size() << std::endl;

  // One wake per third of the lease, even when no producer is running.
  const auto interval = std::chrono::duration_cast<std::chrono::nanoseconds>(
    config.options.liveness_lease).count() / 3;
  const timespec timeout{interval / 1000000000, interval % 1000000000};
  while (sigtimedwait(&signals, nullptr, &timeout) < 0) {
    if (errno != EAGAIN && errno != EINTR) {
      throw std::system_error(errno, std::generic_category(), "sigtimedwait");
    }
    owner.heartbeat();
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Usage: tf2_shm_server --config robot.yaml\n";
    return 0;
  }
  if (argc != 3 || std::string(argv[1]) != "--config") {
    std::cerr << "Usage: tf2_shm_server --config robot.yaml\n";
    return 2;
  }
  try {
    serve(server::load(argv[2]));
  } catch (const std::exception & error) {
    std::cerr << "tf2_shm_server: " << argv[2] << ": " << error.what() << '\n';
    return 1;
  }
  return 0;
}
