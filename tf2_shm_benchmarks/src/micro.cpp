// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Compare the production shared memory buffer and TF2 BufferCore.

#include <tf2/buffer_core.hpp>
#include <unistd.h>

#include <functional>
#include <random>
#include <stdexcept>

#include "measure.hpp"
#include "tf2_shm_core/buffer.hpp"

namespace
{
using tf2_shm::Timestamp;
using tf2_shm::Pose;
using bench::Clock;

Pose x(double value)
{
  return {Eigen::Quaterniond::Identity(), Eigen::Vector3d(value, 0, 0)};
}

geometry_msgs::msg::TransformStamped tf(unsigned child, Timestamp time, double distance)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.frame_id = bench::frame(child - 1);
  message.child_frame_id = bench::frame(child);
  message.header.stamp.nanosec = static_cast<std::uint32_t>(time);
  message.transform.translation.x = distance;
  message.transform.rotation.w = 1;
  return message;
}

void measure(const std::string & backend, const std::string & workload, unsigned capacity,
  unsigned depth, const std::vector<Timestamp> & queries, const std::function<double(Timestamp)> & fn)
{
  auto first = bench::Measurements(1);
  first.start();
  first.checksum = fn(queries.front());
  first.record(first.started);
  first.end();
  first.print(backend, workload + "_first", capacity, depth);
  bench::Measurements runs(queries.size());
  runs.start();
  for (const auto stamp : queries) {
    const auto begin = Clock::now();
    const auto result = fn(stamp);
    runs.record(begin);
    runs.checksum += result;
  }
  runs.end();
  runs.print(backend, workload, capacity, depth);
}

void history(unsigned capacity, unsigned depth, unsigned count)
{
  tf2_shm::WriterOptions options;
  options.default_capacity = capacity;
  options.liveness_lease = std::chrono::minutes(5);
  options.shm_namespace = "micro_" + std::to_string(getpid());
  tf2_shm::GraphWriter writer(options);
  tf2::BufferCore original(tf2::Duration(capacity * 1000));
  for (unsigned child = 1; child <= depth; ++child) {
    const bool is_static = child % 3 == 0;
    for (unsigned sample = 0; sample < (is_static ? 1U : capacity); ++sample) {
      const auto stamp = Timestamp(sample) * 1000 + 1000;
      writer.insert(bench::frame(child - 1), bench::frame(child), stamp, x(sample), is_static);
      original.setTransform(tf(child, stamp, sample), "bench", is_static);
    }
  }
  tf2_shm::BufferOptions client;
  client.shm_namespace = options.shm_namespace;
  tf2_shm::Buffer buffer(client);
  auto target = buffer.getFrameId(bench::frame(0));
  auto source = buffer.getFrameId(bench::frame(depth));
  std::mt19937 random(67);

  for (const std::string workload : {"latest", "exact", "interpolation", "random", "recent",
      "static", "advanced"})
  {
    if (workload == "static" && depth < 3) {continue;}
    const auto target_name = bench::frame(workload == "static" ? 2 : 0);
    const auto source_name = bench::frame(workload == "static" ? 3 : depth);
    const auto active_target = workload == "static" ? buffer.getFrameId(target_name) : target;
    const auto active_source = workload == "static" ? buffer.getFrameId(source_name) : source;
    std::vector<Timestamp> queries(count);
    for (auto & stamp : queries) {
      if (workload == "latest") {stamp = 0;}
      else if (workload == "exact") {stamp = (capacity / 2) * 1000;}
      else if (workload == "interpolation" || workload == "advanced") {stamp = 1001 + 500 * capacity;}
      else if (workload == "recent") {stamp = capacity * 1000 - 1 - random() % 3000;}
      else {stamp = 1000 + random() % ((capacity - 1) * 1000);}
    }
    if (workload == "advanced") {
      const auto target_time = Timestamp(capacity * 1000);
      measure("tf2_core", workload, capacity, depth, queries, [&](Timestamp stamp) {
          return original.lookupTransform(target_name, tf2::TimePoint(tf2::Duration(target_time)),
            source_name, tf2::TimePoint(tf2::Duration(stamp)), bench::frame(0)).transform.translation.x;
        });
      measure("shm_handle", workload, capacity, depth, queries, [&](Timestamp stamp) {
          const auto result = buffer.lookupTransform(target, target_time, source, stamp, target);
          if (!result) {throw std::runtime_error(tf2_shm::describe(result.status));}
          return result.pose.translation.x();
        });
      continue;
    }
    measure("tf2_core", workload, capacity, depth, queries, [&](Timestamp stamp) {
        return original.lookupTransform(target_name, source_name,
          tf2::TimePoint(tf2::Duration(stamp))).transform.translation.x;
      });
    auto strict = [](const tf2_shm::Result & result) {
        if (!result) {throw std::runtime_error(tf2_shm::describe(result.status));}
        return result.pose.translation.x();
      };
    measure("shm_handle", workload, capacity, depth, queries, [&](Timestamp stamp) {
        return strict(buffer.lookupTransform(active_target, active_source, stamp));
      });
    measure("shm_string", workload, capacity, depth, queries, [&](Timestamp stamp) {
        return strict(buffer.lookupTransform(target_name, source_name, stamp));
      });

  }

  if (depth < 8) {return;}
  for (const std::size_t points : {1000, 10000, 100000}) {
    std::vector<Timestamp> stamps(points);
    std::vector<double> xyz(3 * points, 1.0), output(3 * points);
    for (std::size_t i = 0; i < points; ++i) {
      stamps[i] = 1000 + i * (capacity - 1ULL) * 1000 / points;
    }
    const auto moving_name = bench::frame(1);
    const auto fixed_name = bench::frame(0);
    const auto source_name = bench::frame(depth);
    const auto moving_target = buffer.getFrameId(moving_name);
    for (const auto workload : {"deskew_sorted", "deskew_unsorted"}) {
      if (std::string(workload) == "deskew_unsorted") {
        std::shuffle(stamps.begin(), stamps.end(), random);
      }
      bench::Measurements batch(15);
      batch.start();
      for (int i = 0; i < 15; ++i) {
        const auto begin = Clock::now();
        if (!buffer.batch(moving_target, 1000, source, target, stamps.data(), stamps.size(),
          output.data(), xyz.data()))
        {
          throw std::runtime_error("deskew lookup failed");
        }
        batch.record(begin);
        batch.checksum += output.front();
      }
      batch.end();
      batch.print("shm_batch", std::string(workload) + "_" + std::to_string(points),
        capacity, depth, 1, points);
      std::vector<double> reference(3 * points);
      bench::Measurements individual(5);
      individual.start();
      for (int i = 0; i < 5; ++i) {
        const auto begin = Clock::now();
        for (std::size_t j = 0; j < points; ++j) {
          const auto expected = original.lookupTransform(moving_name,
              tf2::TimePoint(tf2::Duration(1000)), source_name,
              tf2::TimePoint(tf2::Duration(stamps[j])), fixed_name);
          const auto & t = expected.transform.translation;
          const auto & q = expected.transform.rotation;
          Eigen::Map<Eigen::Vector3d> transformed(reference.data() + 3 * j);
          transformed = Eigen::Vector3d(t.x, t.y, t.z) +
            Eigen::Quaterniond(q.w, q.x, q.y, q.z) * Eigen::Map<const Eigen::Vector3d>(xyz.data() + 3 * j);
        }
        individual.record(begin);
        individual.checksum += reference.front();
      }
      individual.end();
      for (std::size_t j = 0; j < points; ++j) {
        const Eigen::Map<const Eigen::Vector3d> expected(reference.data() + 3 * j);
        const Eigen::Map<const Eigen::Vector3d> actual(output.data() + 3 * j);
        if ((expected - actual).norm() > 1e-8) {
          throw std::runtime_error("shared memory deskew diverges from TF2 BufferCore");
        }
      }
      individual.print("tf2_individual", std::string(workload) + "_" + std::to_string(points),
        capacity, depth, 1, points);
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const unsigned count = argc > 1 ? std::stoul(argv[1]) : 3000;
    if (!count) {throw std::invalid_argument("iterations must be positive");}
    bench::header();
    for (const auto capacity : {128U, 256U, 512U, 1024U, 2048U, 4096U, 16384U, 65536U}) {
      history(capacity, 1, count);
    }
    for (const auto depth : {3U, 8U, 16U}) {history(1024, depth, count);}
  } catch (const std::exception & error) {
    std::cerr << "microbenchmark: " << error.what() << '\n';
    return 1;
  }
}
