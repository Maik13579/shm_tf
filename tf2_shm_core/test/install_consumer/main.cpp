// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Exercise an installed core with a writer and a reader in separate processes.

#include <future>
#include <iostream>
#include <sys/wait.h>
#include <unistd.h>

#include <tf2_shm_core/buffer.hpp>

namespace
{
using namespace std::chrono_literals;
using namespace tf2_shm;

int publish(const WriterOptions & options, int commands)
{
  GraphWriter writer(options);
  const Pose first{Eigen::Quaterniond::Identity(), Eigen::Vector3d{1, 0, 0}};
  const Pose second{Eigen::Quaterniond::Identity(), Eigen::Vector3d{2, 0, 0}};
  if (writer.insert("map", "sensor", 10, first).status != InsertStatus::accepted) {return 1;}
  char advance;
  if (read(commands, &advance, 1) != 1) {return 1;}
  if (writer.insert("map", "sensor", 20, second).status != InsertStatus::accepted) {return 1;}
  // Keep the writer mapped until the reader closes its end of the pipe.
  return read(commands, &advance, 1) == 0 ? 0 : 1;
}
}  // namespace

int main()
{
  WriterOptions options;
  options.domain_id = 0;
  options.shm_namespace = "install_" + std::to_string(getpid()) + "_" +
    std::to_string(monotonic_now_ns());
  int commands[2];
  if (pipe(commands) < 0) {return 1;}
  const auto child = fork();
  if (child < 0) {return 1;}
  if (child == 0) {
    close(commands[1]);
    return publish(options, commands[0]);
  }
  close(commands[0]);
  BufferOptions reader_options;
  reader_options.domain_id = options.domain_id;
  reader_options.shm_namespace = options.shm_namespace;
  Buffer reader(reader_options);
  const auto first = reader.lookupTransform("map", "sensor", 10, 2s);
  bool ok = first && first.pose.translation.x() == 1;
  if (ok) {
    auto waiting = std::async(std::launch::async, [&] {
        return reader.lookupTransform("map", "sensor", 20, 2s);
      });
    const bool pending = waiting.wait_for(20ms) == std::future_status::timeout;
    const bool sent = write(commands[1], "x", 1) == 1;
    const auto second = waiting.get();
    ok = pending && sent && second && second.pose.translation.x() == 2;
  }
  close(commands[1]);
  int status{};
  if (waitpid(child, &status, 0) != child || !WIFEXITED(status) || WEXITSTATUS(status) != 0 || !ok) {
    std::cerr << "Installed C++ writer and reader did not exchange both transforms\n";
    return 1;
  }
}
