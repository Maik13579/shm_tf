// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Collect latency samples and emit comparable benchmark statistics.

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

namespace bench
{
using Clock = std::chrono::steady_clock;
using Ns = std::chrono::duration<double, std::nano>;

inline double cpu_seconds()
{
  timespec time{};
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &time);
  return time.tv_sec + time.tv_nsec / 1e9;
}

inline void header()
{
  std::cout << "backend,workload,capacity,depth,readers,samples,mean_ns,median_ns,min_ns,max_ns,"
    "stddev_ns,p95_ns,p99_ns,p999_ns,operations_per_second,cpu_seconds,errors,retries,checksum\n";
}

struct Measurements
{
  std::vector<double> samples;
  Clock::time_point started;
  double started_cpu{};
  double elapsed{}, cpu{};
  std::size_t errors{}, retries{};
  double checksum{};

  explicit Measurements(std::size_t count) {samples.reserve(count);}

  void start()
  {
    started_cpu = cpu_seconds();
    started = Clock::now();
  }

  void end()
  {
    elapsed = std::chrono::duration<double>(Clock::now() - started).count();
    cpu = cpu_seconds() - started_cpu;
  }

  void record(Clock::time_point beginning)
  {
    samples.push_back(Ns(Clock::now() - beginning).count());
  }

  void print(const std::string & backend, const std::string & workload, unsigned capacity,
    unsigned depth, unsigned readers = 1, std::size_t operations_per_sample = 1)
  {
    if (samples.empty()) {return;}
    std::sort(samples.begin(), samples.end());
    const auto count = samples.size();
    const auto mean = std::accumulate(samples.begin(), samples.end(), 0.0) / count;
    const auto variance = std::accumulate(samples.begin(), samples.end(), 0.0,
        [&](double sum, double value) {return sum + (value - mean) * (value - mean);}) / count;
    const auto quantile = [&](double q) {
        const double index = (count - 1) * q;
        const auto lower = static_cast<std::size_t>(index);
        const auto upper = std::min(lower + 1, count - 1);
        return samples[lower] + (index - lower) * (samples[upper] - samples[lower]);
      };
    std::cout << std::setprecision(10) << backend << ',' << workload << ',' << capacity << ',' <<
      depth << ',' << readers << ',' << count << ',' << mean << ',' << quantile(0.5) << ',' <<
      samples.front() << ',' << samples.back() << ',' << std::sqrt(variance) << ',' <<
      quantile(0.95) << ',' << quantile(0.99) << ',';
    if (count >= 1000) {std::cout << quantile(0.999);}
    std::cout << ',' << count * operations_per_sample / elapsed << ',' << cpu << ',' <<
      errors << ',' << retries << ',' << checksum << '\n';
  }
};

inline std::string frame(unsigned id) {return "bench_" + std::to_string(id);}
}  // namespace bench
