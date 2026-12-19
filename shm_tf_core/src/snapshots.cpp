// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Import changed registry descriptors while preserving usable local mappings.

#include "buffer_internal.hpp"
#include "direct_internal.hpp"
#include "queue_internal.hpp"
#include "ring_internal.hpp"

#include <sys/stat.h>

#include <cerrno>
#include <algorithm>
#include <cstring>
#include <map>
#include <stdexcept>
#include <system_error>
#include <tuple>
#include <unordered_set>

namespace shm_tf::detail
{
namespace
{
constexpr auto acquire = std::memory_order_acquire;
constexpr auto release = std::memory_order_release;

bool same_mapping(const FrameInfo & a, const FrameInfo & b)
{
  return a.name == b.name && a.shm_name == b.shm_name && a.capacity == b.capacity &&
         a.shm_size == b.shm_size && a.shm_offset == b.shm_offset &&
         a.is_static == b.is_static && a.has_buffer == b.has_buffer;
}

}  // namespace

GraphCache::GraphCache(ClientOptions config, std::string name)
: options(std::move(config)), base(std::move(name)), discovery_name(base + "_discovery")
{}

std::shared_ptr<GraphCache> make_graph_cache(ClientOptions options)
{
  if (options.max_depth == 0 || options.max_depth > 16384 ||
    options.max_retries == 0 || options.max_retries > 1024 || options.recent_samples > 64)
  {
    throw std::invalid_argument("invalid lookup depth, retry count or recent sample limit");
  }
  auto base = namespace_base(options);
  if (!options.use_shared_backend) {
    return std::make_shared<GraphCache>(std::move(options), std::move(base));
  }
  auto key = std::make_tuple(base, options.eager_mapping, options.prefault,
      options.max_retries, options.max_depth, options.recent_samples, options.use_futex_waitv);
  // Construction alone looks in the pool. Lookups use the acquired cache
  // directly. Weak values let the last handle release its mappings normally.
  static std::mutex mutex;
  static std::map<decltype(key), std::weak_ptr<GraphCache>> caches;
  std::lock_guard lock(mutex);
  for (auto it = caches.begin(); it != caches.end();) {
    if (it->second.expired()) {it = caches.erase(it);}
    else {++it;}
  }
  auto & entry = caches[std::move(key)];
  if (auto existing = entry.lock()) {return existing;}
  auto cache = std::make_shared<GraphCache>(std::move(options), std::move(base));
  entry = cache;
  return cache;
}

std::shared_ptr<const Snapshot> GraphCache::pin() const
{
  static std::atomic<unsigned> next{};
  thread_local const unsigned index = next.fetch_add(1, std::memory_order_relaxed);
  auto & slot = readers[index % readers.size()];
  std::lock_guard lock(slot.mutex);
  if (!slot.snapshot) {
    auto current = std::atomic_load_explicit(&graph, acquire);
    if (!current) {return {};}

    // Alias the same snapshot with a separate reference count per slot.
    // Keep the control blocks on separate cache lines under concurrent reads.
    struct alignas(64) Owner {std::shared_ptr<const Snapshot> snapshot;};
    auto owner = std::make_shared<Owner>();
    owner->snapshot = std::move(current);
    slot.snapshot = {owner, owner->snapshot.get()};
  }
  return slot.snapshot;
}

void GraphCache::publish(std::shared_ptr<const Snapshot> next) const
{
  // Callers hold graph_mutex. Readers release the slot lock before any refresh.
  std::atomic_store_explicit(&graph, std::move(next), release);
  for (auto & slot : readers) {
    std::lock_guard lock(slot.mutex);
    slot.snapshot.reset();
  }
}

void GraphCache::clear()
{
  std::lock_guard lock(graph_mutex);
  publish({});
  std::atomic_store_explicit(&registry, std::shared_ptr<const RegistryMapping>{}, release);
}

const DiscoveryHeader * GraphCache::discover() const
{
  if (const auto * mapped = discovery.load(acquire)) {return mapped;}
  std::lock_guard lock(graph_mutex);
  if (const auto * mapped = discovery.load(acquire)) {return mapped;}
  try {
    auto mapping = SharedMemory::open(discovery_name, sizeof(DiscoveryHeader));
    const auto * header = static_cast<const DiscoveryHeader *>(mapping.data());
    if (header->magic.load(acquire) != discovery_magic || header->abi != abi_version) {
      throw std::runtime_error("incompatible stable discovery object: " + discovery_name);
    }
    discovery_mapping = std::make_unique<SharedMemory>(std::move(mapping));
    discovery.store(header, release);
    return header;
  } catch (const std::system_error & error) {
    if (error.code().value() == ENOENT) {return nullptr;}
    throw;
  }
}

void GraphCache::discard(std::uint64_t token) const
{
  std::lock_guard lock(graph_mutex);
  const auto * mapped = discovery.load(acquire);
  if (!mapped || mapped->state.load(acquire) != token) {return;}
  publish({});
  std::atomic_store_explicit(&registry, std::shared_ptr<const RegistryMapping>{}, release);
}

std::shared_ptr<const RegistryMapping> GraphCache::attach(std::uint64_t token) const
{
  const auto instance = token & ~online_bit;
  auto current = std::atomic_load_explicit(&registry, acquire);
  if (current && current->header->instance == instance) {return current;}
  std::lock_guard lock(graph_mutex);
  current = std::atomic_load_explicit(&registry, acquire);
  if (current && current->header->instance == instance) {return current;}
  if (discovery.load(acquire)->state.load(acquire) != token) {return {};}
  try {
    current = std::make_shared<detail::RegistryMapping>(instance_base(base, instance),
      instance, options.prefault);
  } catch (const std::runtime_error &) {
    if (discovery.load(acquire)->state.load(acquire) != token) {return {};}
    throw;
  }
  std::atomic_store_explicit(&registry, current, release);
  publish({});
  return current;
}

std::shared_ptr<const Snapshot> GraphCache::refresh(const std::shared_ptr<const RegistryMapping> & map,
  const DiscoveryHeader & discovery_header, std::uint64_t token) const
{
  const auto & header = *map->header;
  const auto revision = header.revision.load(acquire);
  auto previous = std::atomic_load_explicit(&graph, acquire);
  if (previous && previous->token == token && previous->revision == revision) {return previous;}
  if (revision & 1U) {return {};}
  std::lock_guard lock(graph_mutex);
  previous = std::atomic_load_explicit(&graph, acquire);
  if (previous && previous->token == token && previous->revision == revision) {return previous;}
  if (discovery_header.state.load(acquire) != token) {return {};}
  if (previous && (previous->token != token || previous->revision > revision)) {return {};}
  // A concurrent clear can replace the mapping without changing the token.
  // Never borrow static ring views across different mappings.
  if (std::atomic_load_explicit(&registry, acquire) != map) {return {};}
  auto fresh = std::make_shared<Snapshot>();
  fresh->registry = map;
  fresh->token = token;
  fresh->revision = revision;
  fresh->generation = token & ~online_bit;
  const auto count = header.frame_count.load(acquire);
  const bool append_only = previous &&
    header.last_existing_frame_change.load(std::memory_order_relaxed) <= previous->revision;
  const bool imported = import_frames(*fresh, previous.get(), base, count, append_only);
  std::atomic_thread_fence(acquire);
  if (header.revision.load(std::memory_order_relaxed) != revision ||
    discovery_header.state.load(acquire) != token)
  {
    return {};
  }
  if (!imported) {throw std::runtime_error("invalid frame registry descriptors");}
  // Adding frames cannot invalidate paths between previously published IDs.
  fresh->paths = append_only ? previous->paths : std::make_shared<PathCache>();
  if (previous && !append_only) {retain_paths(*fresh, *previous);}
  if (options.eager_mapping) {
    Attempt attempt{*fresh, options};
    const auto first = append_only ? static_cast<FrameId>(previous->frames.size()) : 1U;
    for (FrameId id = first; id <= count; ++id) {
      if (fresh->frames[id].info.has_buffer && !attempt.map(id)) {
        throw std::runtime_error("could not eagerly map frame ring");
      }
    }
  }
  publish(fresh);
  return fresh;
}

void FrameTable::grow(std::size_t count)
{
  // Keep the index at most half full, with an empty slot even on an empty graph.
  if (names_.empty() || count > names_.size() / 2) {
    std::size_t capacity = 8;
    while (capacity < count * 2) {capacity *= 2;}
    names_.assign(capacity, invalid_frame);
    for (FrameId id = 1; id < size_; ++id) {
      names_[slot((*this)[id].info.name)] = id;
    }
  }
  size_ = count + 1;  // ID zero is reserved.
  blocks_.resize((size_ + width - 1) / width);
}

bool FrameTable::set(Frame frame)
{
  const auto id = frame.info.id;
  auto & block = blocks_[id / width];
  // The builder pins the previous snapshot, so only newly allocated or
  // already copied blocks can have a single owner during import.
  if (!block) {block = std::make_shared<Block>();}
  else if (block.use_count() != 1) {block = std::make_shared<Block>(*block);}

  auto & entry = (*block)[id % width];
  if (!entry.info.id) {
    auto & indexed = names_[slot(frame.info.name)];
    if (indexed) {return false;}
    indexed = id;
  } else if (entry.info.name != frame.info.name) {
    return false;
  }
  entry = std::move(frame);
  return true;
}

bool import_frames(Snapshot & fresh, const Snapshot * previous, const std::string & base,
  std::uint32_t count, bool append_only)
{
  const auto & registry = *fresh.registry;
  if (count > registry.header->max_frames ||
    (previous && count + 1U < previous->frames.size()))
  {
    return false;
  }
  if (previous) {fresh.frames = previous->frames;}
  const auto first = append_only ? static_cast<FrameId>(fresh.frames.size()) : 1U;
  fresh.frames.grow(count);
  const auto ring_prefix = instance_base(base, fresh.token & ~online_bit);
  for (FrameId id = first; id <= count; ++id) {
    const auto & descriptor = registry.descriptors[id];
    const auto version = descriptor.version.load(std::memory_order_relaxed);
    const auto * old = previous && id < previous->frames.size() ? &previous->frames[id] : nullptr;
    if (old && old->info.version == version) {continue;}
    const auto size = strnlen(descriptor.name, frame_name_bytes);
    if (!version || version > fresh.revision || !size || size == frame_name_bytes) {return false;}
    Frame frame;
    auto & info = frame.info;
    info.id = id;
    info.version = version;
    info.name.assign(descriptor.name, size);
    info.parent = descriptor.parent.load(std::memory_order_relaxed);
    info.capacity = descriptor.capacity.load(std::memory_order_relaxed);
    info.is_static = descriptor.is_static.load(std::memory_order_relaxed) != 0;
    const auto static_slot = descriptor.static_slot.load(std::memory_order_relaxed);
    info.has_buffer = info.capacity != 0;
    if (info.parent > count || info.parent == id || info.has_buffer != (info.parent != invalid_frame) ||
      static_cast<bool>(static_slot) != info.is_static || static_slot > count ||
      (info.is_static && !info.has_buffer))
    {
      return false;
    }
    if (info.has_buffer) {
      if (!valid_capacity(info.capacity) || (info.is_static && info.capacity != 1U)) {return false;}
      if (static_slot) {
        const auto location = static_ring_location(static_slot, registry.page_size);
        info.shm_name = static_page_object(ring_prefix, location.page);
        info.shm_offset = location.offset;
      } else {
        info.shm_name = frame_object(ring_prefix, id);
      }
      info.shm_size = ring_size(info.capacity);
      if (old && old->info.has_buffer) {
        if (!same_mapping(old->info, info)) {return false;}
        frame.mapping = old->mapping;
      } else {
        frame.mapping = std::make_shared<detail::MappedRing>();
      }
    }
    if (!fresh.frames.set(std::move(frame))) {return false;}
  }
  return true;
}

void retain_paths(Snapshot & fresh, const Snapshot & previous)
{
  const auto unchanged = [&](const detail::Edge & edge) {
      return fresh.frames[edge.child].info.parent == edge.parent &&
             fresh.frames[edge.child].mapping == previous.frames[edge.child].mapping;
    };
  for (std::size_t i = 0; i < previous.paths->size(); ++i) {
    const auto & bucket = (*previous.paths)[i];
    for (auto * entry = bucket.head.load(acquire); entry; entry = entry->next) {
      const auto & path = entry->path;
      if (std::all_of(path->source_edges.begin(), path->source_edges.end(), unchanged) &&
        std::all_of(path->target_edges.begin(), path->target_edges.end(), unchanged))
      {
        (*fresh.paths)[i].insert(path);
      }
    }
  }
}

Status Attempt::buffer_info(const std::string & base, Buffer::BufferInfo & output) const
{
  const auto max_frames = snapshot.registry->header->max_frames;
  const auto known = static_cast<std::uint32_t>(snapshot.frames.size() - 1);
  output = {snapshot.generation, snapshot.revision, max_frames, known, 0, 0,
    registry_size(max_frames), 0, 0};
  const auto instance = instance_base(base, snapshot.generation);
  const auto count_blocks = [&](const std::string & name, bool required) {
      struct stat info {};
      if (stat(("/dev/shm" + name).c_str(), &info) < 0) {return !required && errno == ENOENT;}
      if (!S_ISREG(info.st_mode) || info.st_blocks < 0) {return false;}
      // Linux reports st_blocks in 512-byte units, independent of the page size.
      output.reserved_shm_bytes += 512U * static_cast<std::uint64_t>(info.st_blocks);
      return true;
    };
  if (!count_blocks(base + "_discovery", true) || !count_blocks(instance + "_registry", true) ||
    !count_blocks(detail::direct_control_object(instance), false))
  {
    return Status::mapping_error;
  }
  output.reserved_shm_bytes += detail::queue_reservation(instance);
  std::unordered_set<std::string_view> counted_static_pages;
  for (std::size_t i = 1; i < snapshot.frames.size(); ++i) {
    const auto & frame = snapshot.frames[i].info;
    if (frame.has_buffer) {
      ++(frame.is_static ? output.static_frames : output.dynamic_frames);
      output.published_ring_bytes += frame.shm_size;
      if ((!frame.is_static || counted_static_pages.insert(frame.shm_name).second) &&
        !count_blocks(frame.shm_name, true))
      {
        return Status::mapping_error;
      }
    } else if (!count_blocks(frame_object(instance, frame.id), false)) {
      // A root may have a preallocated ring that has not been published yet.
      return Status::mapping_error;
    }
  }
  return Status::ok;
}

Status Attempt::history(FrameId id, Buffer::FrameHistory & entry) const
{
  const auto & frame = snapshot.frames[id].info;
  entry = {frame, {}};
  if (!frame.has_buffer) {return Status::ok;}
  const auto * ring = map(id);
  if (!ring) {return Status::mapping_error;}
  const auto latest = ring->header->latest.load(std::memory_order_acquire);
  const auto oldest = ring->oldest(latest);
  if (latest < oldest) {return Status::ok;}
  if (!ring->timestamp(oldest, entry.history.oldest) ||
    !ring->timestamp(latest, entry.history.newest))
  {
    entry.history = {};
    return Status::busy;
  }
  entry.history.retained = latest - oldest + 1;
  return Status::ok;
}

void Attempt::inspect_failure(FrameId child, Timestamp stamp, Status status) const
{
  if (status != Status::past && status != Status::future && status != Status::empty) {return;}
  const auto & frame = snapshot.frames[child].info;
  inspection->child = frame.name;
  inspection->current_parent = snapshot.frames[frame.parent].info.name;
  inspection->requested = stamp;
  Buffer::FrameHistory entry;
  if (history(child, entry) != Status::ok || !entry.history.retained) {return;}
  // The writer can advance the ring between the failed read and this inspection.
  if ((status == Status::past && stamp < entry.history.oldest) ||
    (status == Status::future && stamp > entry.history.newest))
  {
    inspection->history = entry.history;
  }
}
}  // namespace shm_tf::detail
