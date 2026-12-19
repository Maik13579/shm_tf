// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "config.hpp"

#include <pthread.h>
#include <signal.h>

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

  shm_tf::GraphWriter owner(config.options);
  config.model.apply(owner);
  std::cout << "Ready " << shm_tf::namespace_base(config.options)
            << " static=" << owner.stats().static_frames
            << " direct=" << config.options.direct_writers.size()
            << " queues=" << config.options.transform_writers.size() << std::endl;

  int signal;
  if (const int error = sigwait(&signals, &signal)) {
    throw std::system_error(error, std::generic_category(), "sigwait");
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Usage: shm_tf_server --config robot.yaml\n";
    return 0;
  }
  if (argc != 3 || std::string(argv[1]) != "--config") {
    std::cerr << "Usage: shm_tf_server --config robot.yaml\n";
    return 2;
  }
  try {
    serve(server::load(argv[2]));
  } catch (const std::exception & error) {
    std::cerr << "shm_tf_server: " << argv[2] << ": " << error.what() << '\n';
    return 1;
  }
  return 0;
}
