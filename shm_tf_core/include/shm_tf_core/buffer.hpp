// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare reader options, frame handles, and transform lookup APIs.

#pragma once

#include "shm_tf_core/cancellation.hpp"
#include "shm_tf_core/graph.hpp"
#include "shm_tf_core/velocity.hpp"

#include <array>
#include <memory>
#include <optional>
#include <string_view>

namespace shm_tf
{
class AsyncWaiter;

/// Reader limits and mapping policy for one shared-memory namespace.
struct BufferOptions : NamespaceOptions
{
  bool eager_mapping{false};
  bool prefault{false};
  unsigned max_retries{8};
  unsigned max_depth{1024};
  unsigned recent_samples{4};
  bool use_futex_waitv{true};
  /// Share the local graph, mappings, and paths with matching buffers in this process.
  bool use_shared_backend{true};
};

using ClientOptions = BufferOptions;

/// Compact frame ID bound to the listener instance that assigned it.
struct FrameHandle
{
  FrameId id{};
  std::uint64_t generation{};
  explicit operator bool() const noexcept {return id != invalid_frame;}
};

struct Lookup
{
  FrameHandle target, source;
  Timestamp target_time{}, source_time{};
  FrameHandle fixed;
};

struct MatrixResult
{
  Status status;
  Timestamp timestamp;
  Eigen::Matrix4d matrix;
  explicit operator bool() const noexcept {return status == Status::ok;}
};

struct BatchResult
{
  Status status{Status::ok};
  std::size_t completed{};
  explicit operator bool() const noexcept {return status == Status::ok;}
};

/// Read-only shared memory client. Discovery and graph refresh run on demand.
/// By default, buffers with matching settings share local mappings and graph caches.
/// A Buffer can be shared across threads. Destroy it after joining its callers.
class Buffer
{
public:
  explicit Buffer(ClientOptions options = {});
  ~Buffer();
  Buffer(const Buffer &) = delete;
  Buffer & operator=(const Buffer &) = delete;

  /// Stop new lookups and notify local waiters. Join callers before destruction.
  void close() noexcept;

  /// Resolve a current frame name. An empty handle indicates lookup failure.
  FrameHandle getFrameId(std::string_view name) const;

  /// Map this frame's ring if it has one. Root frames need no mapping.
  Status preload(FrameHandle frame) const;

  /// Cache the current path and map its rings. Lookups still check historical parents.
  Status prepare(FrameHandle target, FrameHandle source) const;

  /// Evict the local graph cache. Buffers using the same backend are affected.
  void clearCache();

  struct BufferInfo
  {
    std::uint64_t instance{}, revision{};
    std::uint32_t max_frames{}, known_frames{}, static_frames{}, dynamic_frames{};
    std::size_t registry_bytes{};
    std::uint64_t published_ring_bytes{}, reserved_shm_bytes{};
  };
  /// Summarize the registry and measure backing pages without mapping rings.
  Status bufferInfo(BufferInfo & output) const;
  /// Also report the listener's registry ABI if it differs from registry_abi_version.
  Status bufferInfo(BufferInfo & output, std::optional<std::uint32_t> * incompatible_abi) const;

  /// POSIX shared memory name this client uses to discover the listener.
  const std::string & discoveryName() const noexcept;

  /// Copy registered frames in ID order. A lazy reader does not open any rings.
  Status frameTopology(std::vector<FrameInfo> & output) const;

  /// Current frame metadata and retained history bounds.
  struct FrameHistory
  {
    FrameInfo frame;
    FrameStats history;
  };
  /// Read history for one frame. If requested, resolve its parent in the same snapshot.
  Status frameHistory(std::string_view name, FrameHistory & output,
    std::string * parent_name = nullptr) const;
  /// Inspect history for all registered frames.
  std::vector<FrameHistory> frameHistory() const;

  /// Return the stored parent at a given time, or an empty handle.
  FrameHandle getParent(FrameHandle child, Timestamp stamp = 0) const;

  using Timeout = std::chrono::nanoseconds;
  /// Optional caller callback checked before and during blocking waits. It may throw.
  using CheckInterrupt = void (*)();

  /// Registry version scoped to one shared-memory namespace.
  struct GraphVersion
  {
    std::uint64_t instance{}, revision{};
  };
  /// Wait for a different registry version and set current on success.
  /// An empty since selects the first available graph. Zero timeout checks once.
  /// Returns stopped if a previously observed listener goes offline or this buffer closes.
  Status waitForGraphChange(GraphVersion since, GraphVersion & current, Timeout timeout = {},
    const Cancellation * cancellation = nullptr, CheckInterrupt check = nullptr) const;

  /// Wait for a latest pose or timestamp different from the last successful result.
  Result waitForTransformChange(std::string_view target, std::string_view source,
    const Result * previous, Timeout timeout, const Cancellation * cancellation = nullptr,
    CheckInterrupt check = nullptr) const;

  /// Return target-from-source at the requested time. Zero selects latest common time.
  /// A positive timeout shares one monotonic deadline across retries and waits.
  /// With an active listener, matching valid names yield identity before frame registration.
  Result lookupTransform(std::string_view target, std::string_view source, Timestamp stamp,
    Timeout timeout = {}) const;
  /// Interruptible overload used by the optional asynchronous compatibility layers.
  Result lookupTransform(std::string_view target, std::string_view source, Timestamp stamp,
    Timeout timeout, const Cancellation * cancellation, CheckInterrupt check = nullptr) const;
  /// A nonblocking lookup and the notifications that can make it ready.
  struct LookupObservation
  {
    Result result;
    std::array<Notification, 3> watches{};  // discovery, registry, and first missing ring
    std::shared_ptr<const void> snapshot;  // retains the mapped registry and rings
    bool retryable{};
    bool needs_discovery{};
  };
  /// The parent Buffer must stay alive while a caller waits on these counters.
  LookupObservation observeLookup(std::string_view target, std::string_view source,
    Timestamp stamp) const;
  /// Observe both legs of a two-time lookup against the same snapshot.
  LookupObservation observeLookup(std::string_view target, Timestamp target_time,
    std::string_view source, Timestamp source_time, std::string_view fixed) const;

  /// Acquire the graph's lazy async worker, or return empty for single-wait fallback.
  std::shared_ptr<AsyncWaiter> asyncWaiter() const;

  /// Outcome of a diagnostic lookup, with details from the same graph snapshot.
  struct LookupInspection
  {
    Result result;
    bool unknown_target{}, unknown_source{};
    std::string child, current_parent;
    Timestamp requested{};
    std::optional<FrameStats> history;
  };
  /// Inspect a nonblocking lookup. Retained bounds are reported if they still explain the failure.
  LookupInspection inspectLookup(std::string_view target, std::string_view source,
    Timestamp stamp) const;

  /// Use already resolved frame handles. Handles expire when the listener is replaced.
  Result lookupTransform(FrameHandle target, FrameHandle source, Timestamp stamp,
    Timeout timeout = {}, CheckInterrupt check = nullptr) const;
  /// Compose source-to-fixed at source_time with fixed-to-target at target_time.
  /// Each zero time selects the latest for its leg. The result carries the target leg's time.
  Result lookupTransform(std::string_view target, Timestamp target_time,
    std::string_view source, Timestamp source_time, std::string_view fixed,
    Timeout timeout = {}) const;
  Result lookupTransform(std::string_view target, Timestamp target_time,
    std::string_view source, Timestamp source_time, std::string_view fixed,
    Timeout timeout, const Cancellation * cancellation, CheckInterrupt check = nullptr) const;
  /// Frame-handle overload for a two-time lookup through a fixed frame.
  Result lookupTransform(FrameHandle target, Timestamp target_time,
    FrameHandle source, Timestamp source_time, FrameHandle fixed, Timeout timeout = {},
    CheckInterrupt check = nullptr) const;

  /// Check availability with the same status, deadlines and cancellation as a lookup.
  Status transformStatus(std::string_view target, std::string_view source, Timestamp stamp,
    Timeout timeout = {}, const Cancellation * cancellation = nullptr, CheckInterrupt check = nullptr) const;
  Status transformStatus(FrameHandle target, FrameHandle source, Timestamp stamp,
    Timeout timeout = {}, CheckInterrupt check = nullptr) const;
  Status transformStatus(std::string_view target, Timestamp target_time,
    std::string_view source, Timestamp source_time, std::string_view fixed, Timeout timeout = {},
    const Cancellation * cancellation = nullptr, CheckInterrupt check = nullptr) const;
  Status transformStatus(FrameHandle target, Timestamp target_time, FrameHandle source,
    Timestamp source_time, FrameHandle fixed, Timeout timeout = {}, CheckInterrupt check = nullptr) const;

  /// Report whether the corresponding lookup succeeds.
  template<typename ... Args>
  bool canTransform(Args && ... args) const
  {
    return transformStatus(std::forward<Args>(args)...) == Status::ok;
  }

  /// Return status and pose metadata. Write the matrix only on success.
  template<typename ... Args>
  Result lookupMatrix(Eigen::Matrix4d & matrix, Args && ... args) const
  {
    auto result = lookupTransform(std::forward<Args>(args)...);
    if (result) {matrix = result.pose.matrix();}
    return result;
  }

  /// Return timestamp, status, and a homogeneous matrix. Check status before using the matrix.
  template<typename ... Args>
  MatrixResult lookupMatrix(Args && ... args) const
  {
    auto result = lookupTransform(std::forward<Args>(args)...);
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    if (result) {matrix = result.pose.matrix();}
    return {result.status, result.timestamp, matrix};
  }

  /// Copy the frame names along both legs of a historical transform path.
  Status frameChain(std::string_view target, Timestamp target_time, std::string_view source,
    Timestamp source_time, std::string_view fixed, std::vector<std::string> & output) const;

  /// Estimate the tracking frame's velocity about a point in the reference frame.
  VelocityResult lookupVelocity(std::string_view tracking, std::string_view observation,
    std::string_view reference, const Eigen::Vector3d & point, std::string_view point_frame,
    Timestamp time, Timeout interval) const;

  /// Write one row-major matrix or one XYZ triple per input timestamp.
  /// Pass points for XYZ output and leave it null for matrix output.
  /// completed counts the written prefix if a timestamp fails.
  BatchResult batch(FrameHandle target, FrameHandle source, const Timestamp * times,
    std::size_t count, double * output, const double * points = nullptr) const;
  /// Batch time-travel queries through fixed. The target leg is evaluated once.
  BatchResult batch(FrameHandle target, Timestamp target_time, FrameHandle source,
    FrameHandle fixed, const Timestamp * source_times, std::size_t count, double * output,
    const double * points = nullptr) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace shm_tf
