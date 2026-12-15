// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

/// Measure complete batches at a controlled rate, including wakeup of a waiting reader.
#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/transform_writer.hpp"

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace
{
using namespace tf2_shm;
using namespace std::chrono_literals;

void run(int hz, int batches, int size, bool reparent)
{
  WriterOptions config;
  config.shm_namespace = "queue_bench_" + std::to_string(getpid());
  config.transform_writers["perception"] = {{"tag_"}, 128, 16};
  GraphWriter owner(config);
  TransformWriter producer(config, "perception");
  BufferOptions options;
  options.shm_namespace = config.shm_namespace;
  Buffer reader(options);
  std::vector<TransformUpdate> updates;
  for (int i = 0; i < size; ++i) {
    updates.push_back({"front", "tag_" + std::to_string(i), 0, {}, false});
  }

  std::vector<double> submit, visible;
  submit.reserve(batches);
  visible.reserve(batches);
  const auto period = std::chrono::nanoseconds(1000000000 / hz);
  auto tick = std::chrono::steady_clock::now();
  int late = 0;
  for (int i = 1; i <= batches + 20; ++i) {
    for (auto & sample : updates) {
      sample.parent = reparent && (i % 2) ? "rear" : "front";
      sample.timestamp = i;
    }
    owner.heartbeat();
    tick += period;
    std::this_thread::sleep_until(tick);
    const auto start = monotonic_now_ns();
    if (producer.try_enqueue_batch(updates) != EnqueueStatus::queued) {
      throw std::runtime_error("batch refused");
    }
    const auto sent = monotonic_now_ns();
    const auto & last = updates.back();
    if (reader.lookupTransform(last.parent, last.child, i, 1s).status != Status::ok) {
      throw std::runtime_error("last transform unavailable");
    }
    const auto end = monotonic_now_ns();
    if (i > 20) {
      submit.push_back((sent - start) / 1000.0);
      visible.push_back((end - start) / 1000.0);
      late += std::chrono::steady_clock::now() >= tick + period;
    }
  }
  if (owner.queue_stats().front().accepted != std::uint64_t(batches + 20) * size) {
    throw std::runtime_error("unexpected insertion count");
  }
  std::sort(submit.begin(), submit.end());
  std::sort(visible.begin(), visible.end());
  std::cout << hz << ',' << batches << ',' << size << ',' << reparent << ',' << late << ','
            << submit[batches / 2] << ',' << visible[batches / 2] << ','
            << visible[batches * 99 / 100] << '\n';
}
}  // namespace

int main(int argc, char ** argv)
try {
  const int hz = argc > 1 ? std::stoi(argv[1]) : 100;
  const int batches = argc > 2 ? std::stoi(argv[2]) : 300;
  if (argc > 3 || hz < 1 || hz > 10000 || batches < 1 || batches > 1000000) {
    throw std::invalid_argument("expected [hz=1..10000] [batches=1..1000000]");
  }
  std::cout << "hz,batches,size,reparent,late,submit_p50_us,lookup_p50_us,lookup_p99_us\n";
  for (int size : {1, 16, 64}) {
    for (bool reparent : {false, true}) {run(hz, batches, size, reparent);}
  }
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}
