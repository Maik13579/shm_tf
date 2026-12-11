// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief One-shot cancellation for an optional asynchronous lookup.

#pragma once

#include <atomic>
#include <cstdint>

namespace tf2_shm
{
/// A request-local event for both futex vector waits and first-time discovery.
class Cancellation
{
public:
  Cancellation();
  ~Cancellation();
  Cancellation(const Cancellation &) = delete;
  Cancellation & operator=(const Cancellation &) = delete;

  void cancel() noexcept;
  bool cancelled() const noexcept {return word_.load(std::memory_order_acquire) != 0;}
  const std::atomic<std::uint32_t> & word() const noexcept {return word_;}
  int descriptor() const noexcept {return descriptor_;}

private:
  std::atomic<std::uint32_t> word_{0};
  int descriptor_;
};
}  // namespace tf2_shm
