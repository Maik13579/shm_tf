// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Define the ring layout and its reader and writer interfaces.

#pragma once

#include "shm_tf_core/shared_memory.hpp"
#include "shm_tf_core/transform.hpp"

#include <optional>

namespace shm_tf
{
namespace detail {struct Attempt;}

inline constexpr std::uint32_t abi_version = 1;
inline constexpr std::uint64_t ring_magic = 0x54463253484d5231ULL;
inline constexpr std::uint64_t max_sequence = UINT64_MAX >> 1;

/// Ring identity, retained sequence bounds, and the shared notification word.
struct alignas(64) RingHeader
{
  std::atomic<std::uint64_t> magic{0};
  std::uint32_t abi{abi_version};
  FrameId frame{};
  std::uint32_t capacity{};
  std::uint32_t is_static{};
  std::atomic<std::uint64_t> latest{0};
  std::atomic<std::uint64_t> first{1};
  std::atomic<std::uint32_t> notification{0};
  std::atomic<std::uint32_t> active{1};
};

/// Search fields. The low bit of version marks an in-progress write.
struct alignas(16) SampleMetadata
{
  std::atomic<std::uint64_t> version{0};
  std::atomic<Timestamp> timestamp{0};
};

/// Atomically copied pose and the parent that applied at the sample time.
struct alignas(64) SamplePayload
{
  std::atomic<double> translation[3]{};
  std::atomic<double> rotation[4]{};
  std::atomic<FrameId> parent{invalid_frame};
};

static_assert(sizeof(RingHeader) == 64);
static_assert(sizeof(SampleMetadata) == 16 && sizeof(SamplePayload) == 64);
static_assert(alignof(SamplePayload) == 64 && alignof(SampleMetadata) == 16);
static_assert(sizeof(std::atomic<std::uint32_t>) == 4 && alignof(std::atomic<std::uint32_t>) == 4);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic<Timestamp>::is_always_lock_free);
static_assert(std::atomic<double>::is_always_lock_free);

bool valid_capacity(std::uint32_t capacity) noexcept;
std::size_t payload_offset(std::uint32_t capacity) noexcept;
std::size_t ring_size(std::uint32_t capacity) noexcept;

/// A reusable bracket for sequential timestamp queries. A ring revalidates the
/// stored sequences before using them, including after overwrite and reset.
struct SearchCursor
{
  const RingHeader * ring{};
  std::uint64_t lower{}, upper{};
  Timestamp lower_time{}, upper_time{};
};

enum class InsertStatus
{
  accepted, older, duplicate, conflict, invalid, exhausted, registry_full, shm_budget_exceeded,
  delegated, busy, listener_unavailable, stale_handle
};

/// Borrowed view of a mapped ring. The owning mapping must outlive the view.
struct RingView
{
  const RingHeader * header{};
  const SampleMetadata * metadata{};
  const SamplePayload * payload{};

  bool timestamp(std::uint64_t sequence, Timestamp & result) const noexcept;
  /// Copy a slot only when its committed version still matches sequence.
  /// Use lookup() when the sample also needs to respect the current history bounds.
  bool read(std::uint64_t sequence, Sample & result) const noexcept;
  bool committed(std::uint64_t sequence) const noexcept;
  std::uint64_t oldest(std::uint64_t latest) const noexcept;
  /// Select or interpolate a retained sample. A zero stamp selects latest by default.
  /// sequence, if supplied, receives the sequence of the selected lower or exact sample.
  Status lookup(Timestamp stamp, Sample & result, unsigned recent = 4,
    SearchCursor * cursor = nullptr, std::uint64_t * sequence = nullptr, bool use_latest = true) const noexcept;

private:
  friend struct detail::Attempt;
  template<bool with_pose>
  bool read_sample(std::uint64_t sequence, Sample & result) const noexcept;
  template<bool with_pose>
  Status select(Timestamp stamp, Sample & result, unsigned recent, SearchCursor * cursor,
    std::uint64_t * sequence, bool use_latest) const noexcept;
  Status lookup_parent(Timestamp stamp, Sample & result, unsigned recent, bool latest) const noexcept;
};

/// Validates the read-only backing of one ring.
class RingReader
{
public:
  RingReader(const std::string & name, std::size_t size, FrameId frame,
    std::uint32_t capacity, bool is_static, bool prefault = false);

  const RingView & view() const noexcept {return view_;}

private:
  friend struct detail::Attempt;
  RingReader(const SharedMemory & page, std::uint32_t offset, FrameId frame);

  SharedMemory mapping_;
  RingView view_;
};

/// Owns one fixed ring. Call its mutating methods from a single writer.
class RingWriter
{
public:
  RingWriter(const std::string & name, FrameId frame, std::uint32_t capacity, bool is_static);
  ~RingWriter();
  RingWriter(const RingWriter &) = delete;
  RingWriter & operator=(const RingWriter &) = delete;

  /// Validate a sample, publish it, and notify readers if it was accepted.
  InsertStatus insert(Sample sample, bool * overwritten = nullptr);
  /// Remove dynamic history without reusing any logical sequence.
  void reset();
  int signal() noexcept;
  const RingView & view() const noexcept {return view_;}
  const Sample & latest_sample() const noexcept {return latest_sample_;}
  std::uint64_t wake_calls() const noexcept {return wake_calls_;}
  std::uint64_t woken() const noexcept {return woken_;}

private:
  friend class GraphWriter;
  void clear_history() noexcept;
  RingWriter(void * storage, FrameId frame);
  RingWriter(SharedMemory mapping, void * storage, FrameId frame,
    std::uint32_t capacity, bool is_static);
  InsertStatus insert_normalized(const Sample & sample, bool * overwritten);

  SharedMemory mapping_;
  RingHeader * header_;
  SampleMetadata * metadata_;
  SamplePayload * payload_;
  RingView view_;
  Sample latest_sample_;
  std::uint64_t sequence_{0};
  std::uint64_t wake_calls_{0};
  std::uint64_t woken_{0};
  bool delegated_{false};
};
}  // namespace shm_tf
