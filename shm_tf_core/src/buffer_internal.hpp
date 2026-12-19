// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Define local graph snapshots, cached paths, and lookup state.

#pragma once

#include "shm_tf_core/buffer.hpp"

#include <array>
#include <forward_list>
#include <mutex>
#include <unordered_set>

namespace shm_tf::detail
{
struct MappedRing
{
  std::mutex mutex;
  std::unique_ptr<RingReader> owner;
  std::atomic<const RingView *> view{nullptr};
};

struct Frame
{
  FrameInfo info;
  std::shared_ptr<MappedRing> mapping;
};

// Copy only the block pointers and a compact name index on refresh. Published
// frame IDs and names never change within one registry instance.
class FrameTable
{
  static constexpr std::size_t width = 32;
  using Block = std::array<Frame, width>;
  std::vector<std::shared_ptr<Block>> blocks_;
  std::vector<FrameId> names_;
  std::size_t size_{};

  // Linear probing needs no tombstones because IDs are never removed.
  std::size_t slot(std::string_view name) const
  {
    const auto mask = names_.size() - 1;
    auto i = std::hash<std::string_view>{}(name) & mask;
    while (names_[i] && (*this)[names_[i]].info.name != name) {i = (i + 1) & mask;}
    return i;
  }

public:
  std::size_t size() const {return size_;}
  const Frame & operator[](std::size_t id) const {return (*blocks_[id / width])[id % width];}
  FrameId find(std::string_view name) const {return names_[slot(name)];}
  void grow(std::size_t count);
  bool set(Frame frame);
};

struct Edge
{
  FrameId child, parent;
  const RingView * ring;
};

struct StaticSegment
{
  std::size_t begin, end;
  std::vector<std::uint64_t> sequences;
  Pose pose;
};

struct Path
{
  FrameId target, source;
  std::vector<Edge> source_edges, target_edges;
  std::vector<StaticSegment> source_static, target_static;
  bool multiple_dynamic{};
};

// Readers walk immutable entries. Only cold insertions take the bucket lock.
// List nodes stay alive until the last snapshot using this cache is released.
struct PathBucket
{
  struct Entry
  {
    std::shared_ptr<const Path> path;
    const Entry * next;
  };

  static constexpr unsigned automatic_limit = 4;
  std::atomic<const Entry *> head{nullptr};
  std::mutex mutex;
  std::forward_list<Entry> entries;

  const Path * insert(std::shared_ptr<const Path> path)
  {
    entries.push_front({std::move(path), head.load(std::memory_order_relaxed)});
    head.store(&entries.front(), std::memory_order_release);
    return entries.front().path.get();
  }
};

using PathCache = std::array<PathBucket, 32>;

struct Snapshot
{
  std::uint64_t revision{}, token{}, generation{};
  std::shared_ptr<const RegistryMapping> registry;
  FrameTable frames;
  std::shared_ptr<PathCache> paths;
};

/// Share mapping and immutable snapshot ownership between matching readers.
struct GraphCache
{
  GraphCache(ClientOptions config, std::string name);
  std::shared_ptr<const Snapshot> pin() const;
  const DiscoveryHeader * discover() const;
  void discard(std::uint64_t token) const;
  std::shared_ptr<const RegistryMapping> attach(std::uint64_t token) const;
  std::shared_ptr<const Snapshot> refresh(const std::shared_ptr<const RegistryMapping> & map,
    const DiscoveryHeader & discovery_header, std::uint64_t token) const;
  void clear();

  const ClientOptions options;
  const std::string base, discovery_name;
  mutable std::mutex graph_mutex;
  mutable std::unique_ptr<SharedMemory> discovery_mapping;
  mutable std::atomic<const DiscoveryHeader *> discovery{nullptr};
  mutable std::shared_ptr<const RegistryMapping> registry;
  mutable std::weak_ptr<AsyncWaiter> async_waiter;

private:
  void publish(std::shared_ptr<const Snapshot> next) const;

  struct alignas(64) ReaderSlot
  {
    std::mutex mutex;
    std::shared_ptr<const Snapshot> snapshot;
  };
  mutable std::shared_ptr<const Snapshot> graph;
  mutable std::array<ReaderSlot, 16> readers;
};

std::shared_ptr<GraphCache> make_graph_cache(ClientOptions options);

bool import_frames(Snapshot & fresh, const Snapshot * previous, const std::string & base,
  std::uint32_t count, bool append_only);
void retain_paths(Snapshot & fresh, const Snapshot & previous);

// One batch repeats a single frame pair against a pinned snapshot.
struct BatchSearch
{
  const Path * path{};
  std::vector<SearchCursor> cursors;
};

struct Attempt
{
  const Snapshot & snapshot;
  const ClientOptions & options;
  Notification missing{};
  BatchSearch * batch{};
  bool watch{}, needs_common{};
  Buffer::LookupInspection * inspection{};
  std::vector<Notification> * watched_rings{};

  const RingView * map(FrameId id) const;
  void observe_ring(Notification notification);
  Status read(const RingView & ring, Timestamp stamp, bool latest, Sample & sample,
    SearchCursor * cursor = nullptr);
  void inspect_failure(FrameId child, Timestamp stamp, Status status) const;
  const Path * path(FrameId target, FrameId source, bool prepare = false) const;
  Status available(FrameId target, FrameId source, Timestamp stamp);
  Result lookup(FrameId target, FrameId source, Timestamp stamp);
  Result evaluate(FrameId target, FrameId source, Timestamp stamp, bool latest);
  Result walk(FrameId target, FrameId source, Timestamp stamp, bool latest);
  Status chain(FrameId target, FrameId source, Timestamp stamp, std::vector<FrameId> & output);
  Status buffer_info(const std::string & base, Buffer::BufferInfo & output) const;
  Status history(FrameId id, Buffer::FrameHistory & entry) const;
};

VelocityResult velocity(Attempt & attempt, FrameId tracking, FrameId observation,
  FrameId reference, const Eigen::Vector3d & point, FrameId point_frame, Timestamp time,
  Buffer::Timeout interval);

inline bool retryable(Status status)
{
  return status == Status::empty || status == Status::future || status == Status::unknown_frame ||
         status == Status::disconnected || status == Status::busy ||
         status == Status::listener_unavailable;
}
}  // namespace shm_tf::detail
