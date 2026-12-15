// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the graph writer, frame registry metadata, and insertion statistics.

#pragma once

#include "tf2_shm_core/registry.hpp"

#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace tf2_shm
{
struct FrameInfo
{
  FrameId id{}, parent{};
  std::uint64_t version{};
  std::string name, shm_name;
  std::uint32_t capacity{};
  std::uint64_t shm_size{};
  bool is_static{}, has_buffer{};
  std::uint32_t shm_offset{};  // Offset of the ring within its shared-memory object.
};

struct Graph
{
  std::string instance_id;
  std::uint64_t revision{};
  std::uint32_t abi{registry_abi_version};
  std::vector<FrameInfo> frames;
};

/// One named producer owns all children matching any of its literal prefixes.
struct TransformWriterOptions
{
  std::vector<std::string> child_prefixes;
  std::uint32_t queue_capacity{128};
  std::uint32_t ring_capacity{};  ///< Zero inherits default_capacity. Exact overrides win.
  std::uint32_t max_children{};  ///< Zero uses only the graph-wide limits.
};

/// Snapshot of one input queue. Counts are in samples, including batch members.
struct QueueStats
{
  std::string name;
  std::uint64_t submitted{}, depth{}, high_water{}, refused{}, accepted{}, rejected{},
    stale_epoch{}, discarded{};
  std::uint32_t children{};
};

/// Fixed sizes and lease duration selected when a listener starts.
struct WriterOptions : NamespaceOptions
{
  std::uint32_t max_frames{4096};
  std::chrono::milliseconds liveness_lease{3000};
  std::uint32_t default_capacity{1024};
  std::unordered_map<std::string, std::uint32_t> capacities;
  /// Reserve dynamic rings for explicitly configured names before going online.
  bool preallocate_configured{false};
  /// Maximum page-rounded backing for this instance. Zero means unlimited.
  std::uint64_t max_shm_bytes{0};
  /// Child to fixed parent. Reserve these dynamic rings for direct writers at startup.
  std::unordered_map<std::string, std::string> direct_writers;
  /// Empty by default. Configuring queues starts one native consumer for this owner.
  std::map<std::string, TransformWriterOptions> transform_writers;
};

struct FrameStats
{
  std::uint64_t out_of_order{}, retained{}, wake_calls{}, woken{};
  Timestamp oldest{}, newest{};
};

struct WriterStats
{
  std::uint64_t received{}, accepted{}, rejected{}, out_of_order{}, duplicates{},
    invalid{}, registry_full{}, overwrites{}, resets{}, allocated{}, dynamic_frames{}, static_frames{};
  std::uint64_t reserved_rings{};
  /// Page-rounded backing for the active discovery, registry, and ring objects.
  std::uint64_t reserved_bytes{};
  std::uint64_t shm_budget_rejected{};
};

struct Insertion
{
  InsertStatus status{InsertStatus::invalid};
  bool topology_changed{};
  Timestamp previous{};
};

struct TransformUpdate
{
  std::string parent, child;
  Timestamp timestamp{};
  Pose pose;
  bool is_static{};
};

struct BatchInsertion
{
  Insertion result;
  /// Set when storing this update threw. The batch continues with the next update.
  std::exception_ptr error;
};

namespace detail {class RegistryOwner; class DirectControls; class QueueWorker;}

/// Owns the graph and its objects. Serialize all access to a GraphWriter.
class GraphWriter
{
public:
  explicit GraphWriter(WriterOptions options = {});
  ~GraphWriter();
  GraphWriter(const GraphWriter &) = delete;
  GraphWriter & operator=(const GraphWriter &) = delete;

  /// Publish a parent-from-child pose. A child keeps its first publication mode.
  /// Dynamic history accepts increasing times. Equal dynamic times keep the first pose.
  Insertion insert(const std::string & parent, const std::string & child,
    Timestamp timestamp, const Pose & pose, bool is_static = false);
  /// Insert in input order and return one outcome per input. Publish topology in one revision.
  /// The ring samples themselves are written and signalled individually.
  std::vector<BatchInsertion> insert_batch(const std::vector<TransformUpdate> & updates);
  bool is_delegated(const std::string & child) const noexcept;
  /// Clear dynamic histories and advance the clock epoch. Static poses stay available.
  /// If a direct append cannot drain, stop the instance and throw a timeout.
  void reset();
  /// Refresh the listener lease periodically, including when TF input is idle.
  void heartbeat() noexcept;
  /// Mark the listener offline and wake clients that are waiting for data.
  void stop() noexcept;

  /// Copy the current topology and buffer metadata for diagnostics.
  Graph graph() const;
  WriterStats stats() const noexcept;
  std::vector<QueueStats> queue_stats() const;
  FrameStats frame_stats(FrameId id) const;

private:
  friend class detail::QueueWorker;
  std::unique_lock<std::mutex> lock_inputs() const;
  void stop_locked() noexcept;
  std::vector<BatchInsertion> insert_from(std::uint32_t source,
    const std::vector<TransformUpdate> & updates);
  struct Frame;
  struct Batch;
  FrameId intern(const std::string & name);
  Insertion insert(const std::string & parent, const std::string & child,
    Timestamp timestamp, const Pose & pose, bool is_static, Batch * batch, std::uint32_t source = 0);
  void reserve_static_ring(Frame & frame);
  void commit_graph_change() noexcept;
  std::size_t page_size_;
  WriterOptions options_;
  std::unique_ptr<detail::RegistryOwner> registry_;
  std::unique_ptr<detail::DirectControls> direct_;
  std::unordered_map<std::string, FrameId> ids_;
  // The frame rings borrow these pages and are destroyed first.
  std::vector<SharedMemory> static_pages_;
  std::vector<Frame> frames_;
  WriterStats stats_;
  std::unique_ptr<detail::QueueWorker> inputs_;
};
}  // namespace tf2_shm
