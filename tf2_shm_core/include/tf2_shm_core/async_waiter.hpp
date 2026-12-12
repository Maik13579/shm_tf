// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Multiplex deferred lookups against one shared graph.

#pragma once

#include <functional>
#include <optional>

#include "tf2_shm_core/buffer.hpp"

namespace tf2_shm
{
/// Background wait queue shared by clients using the same graph cache.
/// Completion runs on the wait thread and must hand off any application callbacks.
class AsyncWaiter
{
public:
  using Id = std::uint64_t;
  using Probe = std::function<Buffer::LookupObservation()>;
  /// A missing result asks the caller to use its single-request wait.
  using Completion = std::function<void(std::optional<Result>)>;

  explicit AsyncWaiter(std::string discovery_name);
  ~AsyncWaiter();
  AsyncWaiter(const AsyncWaiter &) = delete;
  AsyncWaiter & operator=(const AsyncWaiter &) = delete;

  static bool supported() noexcept;
  static Id nextId() noexcept;
  /// Return false if the caller should use its single-request wait.
  bool add(Id id, Deadline deadline, Probe probe, Completion complete);
  /// Remove a queued request. A completion already taken from the queue may still run.
  void erase(Id id);
  /// Recheck requests after an external event such as closing a client.
  void interrupt();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace tf2_shm
