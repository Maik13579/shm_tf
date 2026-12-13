// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Commit versions and payloads and search retained timestamps.

#include "tf2_shm_core/ring.hpp"
#include "ring_internal.hpp"

#include <algorithm>
#include <limits>
#include <new>
#include <stdexcept>

namespace tf2_shm
{
namespace
{
constexpr auto relaxed = std::memory_order_relaxed;
constexpr auto acquire = std::memory_order_acquire;
constexpr auto release = std::memory_order_release;

std::size_t slot(std::uint64_t sequence, const RingHeader & header)
{
  return sequence & (header.capacity - 1U);
}

std::size_t checked_size(std::uint32_t capacity, bool is_static)
{
  if (!valid_capacity(capacity) || (is_static && capacity != 1)) {
    throw std::invalid_argument("ring capacity must be a nonzero power of two (static: one)");
  }
  return ring_size(capacity);
}

bool identical(const Sample & first, const Sample & second)
{
  return first.parent == second.parent && first.pose.translation == second.pose.translation &&
         (first.pose.rotation.coeffs() == second.pose.rotation.coeffs() ||
         first.pose.rotation.coeffs() == -second.pose.rotation.coeffs());
}
}  // namespace

bool valid_capacity(std::uint32_t capacity) noexcept
{
  return capacity && !(capacity & (capacity - 1U));
}

std::size_t payload_offset(std::uint32_t capacity) noexcept
{
  return (sizeof(RingHeader) + sizeof(SampleMetadata) * capacity + 63U) & ~std::size_t(63U);
}

std::size_t ring_size(std::uint32_t capacity) noexcept
{
  return payload_offset(capacity) + sizeof(SamplePayload) * capacity;
}

RingReader::RingReader(const std::string & name, std::size_t size, FrameId frame,
  std::uint32_t capacity, bool is_static, bool prefault)
: mapping_(SharedMemory::open(name, checked_size(capacity, is_static), prefault))
{
  const auto * base = static_cast<const std::byte *>(mapping_.data());
  const auto * header = reinterpret_cast<const RingHeader *>(base);
  if (size != ring_size(capacity) || header->magic.load(acquire) != ring_magic ||
    header->abi != abi_version || header->frame != frame || header->capacity != capacity ||
    header->is_static != static_cast<std::uint32_t>(is_static))
  {
    throw std::runtime_error("invalid ring metadata: " + name);
  }
  view_ = {header, reinterpret_cast<const SampleMetadata *>(base + sizeof(RingHeader)),
    reinterpret_cast<const SamplePayload *>(base + payload_offset(capacity))};
}

RingWriter::RingWriter(const std::string & name, FrameId frame, std::uint32_t capacity,
  bool is_static)
: mapping_(SharedMemory::create(name, checked_size(capacity, is_static))),
  header_(new (mapping_.writable()) RingHeader),
  metadata_(reinterpret_cast<SampleMetadata *>(
      static_cast<std::byte *>(mapping_.writable()) + sizeof(RingHeader))),
  payload_(reinterpret_cast<SamplePayload *>(
      static_cast<std::byte *>(mapping_.writable()) + payload_offset(capacity))),
  view_{header_, metadata_, payload_}
{
  if (frame == invalid_frame) {throw std::invalid_argument("invalid ring frame");}
  header_->frame = frame;
  header_->capacity = capacity;
  header_->is_static = is_static;
  for (std::uint32_t i = 0; i < capacity; ++i) {
    new (metadata_ + i) SampleMetadata;
    new (payload_ + i) SamplePayload;
  }
  header_->magic.store(ring_magic, release);
}

RingWriter::~RingWriter()
{
  header_->active.store(0, release);
  signal();
}

int RingWriter::signal() noexcept
{
  ++wake_calls_;
  const int count = delegated_ ? notify_shared(header_->notification) : notify(header_->notification);
  if (count > 0) {woken_ += static_cast<unsigned>(count);}
  return count;
}

InsertStatus RingWriter::insert(Sample sample, bool * overwritten)
{
  if (overwritten) {*overwritten = false;}
  if (sample.parent == invalid_frame || sample.parent == header_->frame || !sample.pose.normalize()) {
    return InsertStatus::invalid;
  }
  return insert_normalized(sample, overwritten);
}

InsertStatus RingWriter::insert_normalized(const Sample & sample, bool * overwritten)
{
  const auto status = detail::append_sample(
    {header_, metadata_, payload_}, sequence_, latest_sample_, sample, overwritten);
  if (status == InsertStatus::accepted) {signal();}
  return status;
}

InsertStatus detail::append_sample(WritableRing ring, std::uint64_t & sequence, Sample & previous,
  const Sample & sample, bool * overwritten)
{
  if (overwritten) {*overwritten = false;}
  const auto first = ring.header->first.load(relaxed);
  if (sequence >= first) {
    if (!ring.header->is_static && sample.timestamp < previous.timestamp) {
      return InsertStatus::older;
    }
    if (ring.header->is_static || sample.timestamp == previous.timestamp) {
      if (identical(sample, previous)) {return InsertStatus::duplicate;}
      if (!ring.header->is_static) {return InsertStatus::conflict;}
    }
    if (overwritten) {*overwritten = sequence - first + 1 >= ring.header->capacity;}
  }
  if (sequence == max_sequence) {return InsertStatus::exhausted;}
  const auto index = slot(++sequence, *ring.header);
  const auto version = sequence << 1;
  auto & metadata = ring.metadata[index];
  auto & payload = ring.payload[index];

  // If a reader sees any new field, these fences force its final version
  // check to see this busy store or a later version in modification order.
  metadata.version.store(version | 1U, relaxed);
  std::atomic_thread_fence(release);
  metadata.timestamp.store(sample.timestamp, relaxed);
  for (int i = 0; i < 3; ++i) {payload.translation[i].store(sample.pose.translation[i], relaxed);}
  for (int i = 0; i < 4; ++i) {payload.rotation[i].store(sample.pose.rotation.coeffs()[i], relaxed);}
  payload.parent.store(sample.parent, relaxed);
  metadata.version.store(version, release);
  previous = sample;
  ring.header->latest.store(sequence, release);
  return InsertStatus::accepted;
}

void RingWriter::reset()
{
  if (header_->is_static) {return;}
  const auto latest = delegated_ ? header_->latest.load(acquire) : sequence_;
  header_->first.store(latest + 1, release);
  signal();
}

bool RingView::committed(std::uint64_t sequence) const noexcept
{
  return sequence != 0 && metadata[slot(sequence, *header)].version.load(acquire) == (sequence << 1);
}

bool RingView::timestamp(std::uint64_t sequence, Timestamp & result) const noexcept
{
  const auto & entry = metadata[slot(sequence, *header)];
  if (sequence == 0 || entry.version.load(acquire) != (sequence << 1)) {return false;}
  result = entry.timestamp.load(relaxed);
  std::atomic_thread_fence(acquire);
  return entry.version.load(relaxed) == (sequence << 1);
}

bool RingView::read(std::uint64_t sequence, Sample & result) const noexcept
{
  const auto index = slot(sequence, *header);
  const auto & entry = metadata[index];
  if (sequence == 0 || entry.version.load(acquire) != (sequence << 1)) {return false;}
  result.timestamp = entry.timestamp.load(relaxed);
  const auto & data = payload[index];
  for (int i = 0; i < 3; ++i) {result.pose.translation[i] = data.translation[i].load(relaxed);}
  for (int i = 0; i < 4; ++i) {result.pose.rotation.coeffs()[i] = data.rotation[i].load(relaxed);}
  result.parent = data.parent.load(relaxed);
  std::atomic_thread_fence(acquire);
  return entry.version.load(relaxed) == (sequence << 1);
}

std::uint64_t RingView::oldest(std::uint64_t latest) const noexcept
{
  const auto wrapped = latest >= header->capacity ? latest - header->capacity + 1 : 1;
  return std::max(header->first.load(acquire), wrapped);
}

Status RingView::lookup(Timestamp stamp, Sample & result, unsigned recent,
  SearchCursor * cursor, std::uint64_t * sequence, bool use_latest) const noexcept
{
  if (!header->active.load(acquire)) {return Status::stopped;}
  const auto last = header->latest.load(acquire);
  const auto first = oldest(last);
  if (last < first) {return Status::empty;}

  auto fetch = [&](std::uint64_t selected) {
      if (!read(selected, result) || selected < header->first.load(acquire)) {
        return Status::busy;
      }
      if (sequence) {*sequence = selected;}
      return Status::ok;
    };
  if ((use_latest && stamp == latest_time) || header->is_static) {return fetch(last);}

  Timestamp newest;
  if (!timestamp(last, newest)) {return Status::busy;}
  if (stamp >= newest) {return stamp == newest ? fetch(last) : Status::future;}

  std::uint64_t lo = first, hi = last;
  Timestamp lo_time{}, hi_time = newest;
  if (cursor && cursor->ring == header && cursor->lower >= first && cursor->upper <= last &&
    cursor->lower_time <= stamp)
  {
    if (stamp <= cursor->upper_time) {
      lo = cursor->lower;
      hi = cursor->upper;
      lo_time = cursor->lower_time;
      hi_time = cursor->upper_time;
    } else {
      lo = cursor->upper;
      // Sorted batches normally advance across at most one interval.
      if (lo < hi) {
        Timestamp next_time;
        if (!timestamp(lo + 1, next_time)) {return Status::busy;}
        if (stamp <= next_time) {
          hi = lo + 1;
          hi_time = next_time;
        }
      }
    }
  } else {
    for (unsigned i = 0; i < recent && hi - lo > 1; ++i) {
      Timestamp candidate;
      if (!timestamp(hi - 1, candidate)) {return Status::busy;}
      if (stamp >= candidate) {
        lo = hi - 1;
        break;
      }
      --hi;
      hi_time = candidate;
    }
  }
  if (!timestamp(lo, lo_time)) {return Status::busy;}
  if (stamp < lo_time) {return Status::past;}
  while (hi - lo > 1) {
    const auto middle = lo + (hi - lo) / 2;
    Timestamp middle_time;
    if (!timestamp(middle, middle_time)) {return Status::busy;}
    if (middle_time <= stamp) {
      lo = middle;
      lo_time = middle_time;
    } else {
      hi = middle;
      hi_time = middle_time;
    }
  }
  if (!committed(hi)) {return Status::busy;}
  if (cursor) {*cursor = {header, lo, hi, lo_time, hi_time};}
  if (stamp == hi_time) {return fetch(hi);}
  const auto status = fetch(lo);
  if (status != Status::ok || stamp == lo_time) {return status;}
  Sample upper;
  if (!read(hi, upper) || lo < header->first.load(acquire)) {return Status::busy;}
  // TF2 selects the older sample when the bracket straddles a parent change.
  if (upper.parent == result.parent) {
    // Unsigned subtraction represents the full distance across signed timestamps.
    const auto offset = static_cast<std::uint64_t>(stamp) - static_cast<std::uint64_t>(lo_time);
    const auto span = static_cast<std::uint64_t>(hi_time) - static_cast<std::uint64_t>(lo_time);
    result.pose = result.pose.interpolate(upper.pose, static_cast<double>(offset) /
        static_cast<double>(span));
  }
  return Status::ok;
}
}  // namespace tf2_shm
