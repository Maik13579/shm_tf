// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare POSIX mapping ownership and deadline-based futex helpers.

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

namespace tf2_shm
{
/// Owns a mapping and, only for creators, its exclusive POSIX object name.
class SharedMemory
{
public:
  /// Create exclusively and reserve the backing storage before returning.
  static SharedMemory create(std::string name, std::size_t size);
  /// Attach read-only after checking the exact object size.
  static SharedMemory open(const std::string & name, std::size_t size, bool prefault = false);

  static SharedMemory open_writer(const std::string & name, std::size_t size);
  /// Map the same object whose descriptor the caller holds for an ownership lock.
  static SharedMemory map_writer(int fd, const std::string & name, std::size_t size);
  /// Publish an initialized object by linking its inode into the stable namespace.
  void link_as(const std::string & stable_name) const;

  SharedMemory(SharedMemory && other) noexcept;
  SharedMemory(const SharedMemory &) = delete;
  SharedMemory & operator=(const SharedMemory &) = delete;
  ~SharedMemory();

  const void * data() const noexcept {return address_;}
  void * writable() const noexcept {return writable_ ? address_ : nullptr;}

private:
  friend class RingReader;
  friend class RingWriter;
  SharedMemory() noexcept = default;
  SharedMemory(void * address, std::size_t size, std::string name, bool writable);
  void * address_{};
  std::size_t size_{};
  std::string name_;
  bool writable_{};
};

using Deadline = std::chrono::steady_clock::time_point;
struct Notification
{
  const std::atomic<std::uint32_t> * counter{};
  std::uint32_t observed{};
};

enum class WaitStatus {changed, interrupted, timeout, unsupported, error};

/// Single-writer notification. The return value is the Linux wake count.
int notify(std::atomic<std::uint32_t> & counter) noexcept;
/// Increment and wake when more than one process can notify on the same word.
int notify_shared(std::atomic<std::uint32_t> & counter) noexcept;
int wake_all(std::atomic<std::uint32_t> & word) noexcept;
/// Sleep until the counter changes, the wait is interrupted, or the deadline passes.
WaitStatus wait(Notification notification, Deadline deadline) noexcept;
/// Bridge multiple shared counters into a single interruptible wait without futex_waitv.
WaitStatus wait_many_fallback(const Notification * notifications, std::size_t count,
  Deadline deadline, int stop_fd, int cancel_fd);
/// Wait on one shared counter and local cancellation on older kernels.
WaitStatus wait_single(Notification notification, Deadline deadline, int stop_fd,
  int cancel_fd) noexcept;
/// Wait on up to 128 captured counters using futex_waitv when available.
WaitStatus wait_many(const Notification * notifications, std::size_t count,
  Deadline deadline) noexcept;

inline Notification observe(const std::atomic<std::uint32_t> & counter)
{
  return {&counter, counter.load(std::memory_order_acquire)};
}
}  // namespace tf2_shm
