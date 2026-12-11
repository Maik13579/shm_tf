// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Import changed registry descriptors while preserving usable local mappings.

#include "buffer_internal.hpp"

#include <sys/stat.h>

#include <cerrno>
#include <algorithm>
#include <cstring>

namespace tf2_shm::detail
{
namespace
{
bool same_mapping(const FrameInfo & a, const FrameInfo & b)
{
  return a.name == b.name && a.shm_name == b.shm_name && a.capacity == b.capacity &&
         a.shm_size == b.shm_size && a.is_static == b.is_static && a.has_buffer == b.has_buffer;
}

}  // namespace

bool import_frames(Snapshot & fresh, const Snapshot * previous, const std::string & base,
  std::uint32_t count)
{
  const auto & registry = *fresh.registry;
  if (count > registry.header->max_frames ||
    (previous && count + 1U < previous->frames.size()))
  {
    return false;
  }
  fresh.frames.resize(count + 1U);
  if (previous) {fresh.names = previous->names;}
  fresh.names.reserve(count);
  const auto ring_prefix = instance_base(base, fresh.token & ~online_bit);
  for (FrameId id = 1; id <= count; ++id) {
    auto & frame = fresh.frames[id];
    const auto & descriptor = registry.descriptors[id];
    const auto version = descriptor.version.load(std::memory_order_relaxed);
    const auto * old = previous && id < previous->frames.size() ? &previous->frames[id] : nullptr;
    if (old && old->info.version == version) {
      frame = *old;
      continue;
    }
    const auto size = strnlen(descriptor.name, frame_name_bytes);
    if (!version || version > fresh.revision || !size || size == frame_name_bytes) {return false;}
    auto & info = frame.info;
    info.id = id;
    info.version = version;
    info.name.assign(descriptor.name, size);
    info.parent = descriptor.parent.load(std::memory_order_relaxed);
    info.capacity = descriptor.capacity.load(std::memory_order_relaxed);
    info.is_static = descriptor.is_static.load(std::memory_order_relaxed) != 0;
    info.has_buffer = info.capacity != 0;
    if (info.parent > count || info.parent == id || info.has_buffer != (info.parent != invalid_frame)) {
      return false;
    }
    if (info.has_buffer) {
      if (!valid_capacity(info.capacity) || (info.is_static && info.capacity != 1U)) {return false;}
      info.shm_name = frame_object(ring_prefix, id);
      info.shm_size = ring_size(info.capacity);
      if (old && old->info.has_buffer) {
        if (!same_mapping(old->info, info)) {return false;}
        frame.mapping = old->mapping;
      } else {
        frame.mapping = std::make_shared<detail::MappedRing>();
      }
    }
    if (!old && !fresh.names.emplace(info.name, id).second) {return false;}
  }
  return true;
}

void retain_paths(Snapshot & fresh, const Snapshot & previous)
{
  const auto unchanged = [&](const detail::Edge & edge) {
      return fresh.frames[edge.child].info.parent == edge.parent &&
             fresh.frames[edge.child].mapping == previous.frames[edge.child].mapping;
    };
  for (std::size_t i = 0; i < previous.paths.size(); ++i) {
    const auto & old = previous.paths[i];
    const auto * path = old.path.load(std::memory_order_acquire);
    if (path && std::all_of(path->source_edges.begin(), path->source_edges.end(), unchanged) &&
      std::all_of(path->target_edges.begin(), path->target_edges.end(), unchanged))
    {
      fresh.paths[i].owner = old.owner;
      fresh.paths[i].path.store(path, std::memory_order_relaxed);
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
  if (!count_blocks(base + "_discovery", true) || !count_blocks(instance + "_registry", true)) {
    return Status::mapping_error;
  }
  for (std::size_t i = 1; i < snapshot.frames.size(); ++i) {
    const auto & frame = snapshot.frames[i].info;
    if (frame.has_buffer) {
      ++(frame.is_static ? output.static_frames : output.dynamic_frames);
      output.published_ring_bytes += frame.shm_size;
      if (!count_blocks(frame.shm_name, true)) {return Status::mapping_error;}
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
}  // namespace tf2_shm::detail
