// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "tf2_shm_core/graph.hpp"

namespace tf2_shm
{
/// A queued sample can still be rejected during graph insertion.
enum class EnqueueStatus {queued, full, invalid, busy, listener_unavailable, stale_handle};

/// Read-only wake counter for all committed rings of one producer.
/// Keep this mapping alive while waiting. A notification can cover many samples.
class QueueMonitor
{
public:
  QueueMonitor(const NamespaceOptions & space, std::uint64_t instance,
    const std::string & name, std::uint32_t capacity);
  Notification observe_publications() const noexcept;

private:
  SharedMemory mapping_;
};

/// Exclusive producer for one named input queue. Serialize calls on this handle.
/// Reopen after an owner restart. Only the graph owner creates transform rings.
class TransformWriter
{
public:
  TransformWriter(const NamespaceOptions & space, const std::string & name);
  ~TransformWriter();
  TransformWriter(const TransformWriter &) = delete;
  TransformWriter & operator=(const TransformWriter &) = delete;

  /// Submit one dynamic observation without waiting for space or a graph commit.
  EnqueueStatus try_enqueue(std::string_view parent, std::string_view child,
    Timestamp stamp, const Pose & pose) noexcept;
  /// Submit a timeless transform. Once inserted, it survives dynamic clock resets.
  EnqueueStatus try_enqueue_static(std::string_view parent, std::string_view child,
    const Pose & pose) noexcept;
  /// Enqueue static and dynamic entries together or refuse the entire batch.
  /// The owner validates each entry independently after submission.
  EnqueueStatus try_enqueue_batch(const std::vector<TransformUpdate> & updates) noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace tf2_shm
