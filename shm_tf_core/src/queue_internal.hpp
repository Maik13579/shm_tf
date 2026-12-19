// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "shm_tf_core/transform_writer.hpp"

#include <thread>

namespace shm_tf::detail
{
// Independent of the reader ABI. Only the producer and graph owner use these objects.
inline constexpr std::uint64_t queue_magic = 0x5446325155453033ULL;

struct alignas(64) QueueControl
{
  std::atomic<std::uint64_t> magic{0};
  std::uint64_t reserved_bytes{};
  std::atomic<std::uint64_t> generation{0};  // Odd while resetting or stopped.
  std::atomic<std::uint32_t> notification{0};
};

struct alignas(64) QueueHeader
{
  std::atomic<std::uint64_t> magic{0};
  std::uint32_t capacity{}, id{};
  std::atomic<std::uint64_t> head{0}, refused{0}, high_water{0};
  alignas(64) std::atomic<std::uint64_t> tail{0};
  std::atomic<std::uint32_t> published{0};  // One wake per accepted drain, including new children.
};

struct QueueSlot
{
  std::uint64_t generation;
  Timestamp stamp;
  double translation[3], rotation[4];
  std::uint16_t parent_size, child_size;
  char parent[frame_name_bytes], child[frame_name_bytes];
  // Use one byte of trailing padding. Both names still admit 255 bytes each.
  std::uint8_t is_static;
};

static_assert(sizeof(QueueSlot) == 592 && sizeof(QueueHeader) == 128);

inline std::size_t queue_size(std::uint32_t capacity)
{
  return sizeof(QueueHeader) + sizeof(QueueSlot) * std::size_t(capacity);
}

bool valid_queue_name(std::string_view name);
std::uint64_t check_queues(const WriterOptions & options, std::size_t page);
std::uint64_t queue_reservation(const std::string & instance);

class QueueWorker
{
public:
  QueueWorker(GraphWriter & graph, const std::string & instance, const WriterOptions & options,
    std::size_t page, WriterStats & stats);
  ~QueueWorker();

  void start();
  void begin_reset();
  void end_reset();
  void request_stop();
  void join();
  std::vector<QueueStats> stats() const;
  bool can_create(std::uint32_t id) const;
  void created(std::uint32_t id);

  std::mutex mutex;

private:
  struct Input;
  bool drain(Input & input);
  void run();
  GraphWriter & graph_;
  SharedMemory mapping_;
  QueueControl & control_;
  std::vector<Input> inputs_;
  std::vector<TransformUpdate> updates_;
  std::vector<BatchInsertion> results_;
  std::atomic<bool> stopping_{false};
  std::mutex join_mutex_;
  std::thread thread_;
};
}  // namespace shm_tf::detail
