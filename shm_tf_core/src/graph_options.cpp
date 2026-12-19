// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Validate graph and input reservations before publishing the owner.

#include "shm_tf_core/graph.hpp"

#include "registry_internal.hpp"
#include "direct_internal.hpp"
#include "queue_internal.hpp"
#include "ring_internal.hpp"

#include <cerrno>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <unordered_set>
#include <unistd.h>

namespace shm_tf
{
namespace detail
{
std::size_t reserved_size(std::size_t size, std::size_t page_size)
{
  return (size + page_size - 1) / page_size * page_size;
}

std::size_t registry_backing(std::uint32_t frames, std::size_t page_size)
{
  return reserved_size(sizeof(DiscoveryHeader), page_size) +
         reserved_size(registry_size(frames), page_size);
}

std::uint32_t child_capacity(const WriterOptions & options, const std::string & child)
{
  const auto found = options.capacities.find(child);
  if (found != options.capacities.end()) {return found->second;}
  for (const auto & entry : options.transform_writers) {
    if (!entry.second.ring_capacity) {continue;}
    for (const auto & prefix : entry.second.child_prefixes) {
      if (child.compare(0, prefix.size(), prefix) == 0) {return entry.second.ring_capacity;}
    }
  }
  return options.default_capacity;
}

WriterOptions checked(WriterOptions options, std::size_t page_size)
{
  if (options.direct_drain_timeout.count() <= 0) {
    throw std::invalid_argument("direct writer drain timeout must be positive");
  }
  if (!valid_capacity(options.default_capacity)) {
    throw std::invalid_argument("buffer.default_capacity must be a nonzero power of two");
  }
  for (const auto & [frame, capacity] : options.capacities) {
    if (!detail::valid_frame_name(frame) || !valid_capacity(capacity)) {
      throw std::invalid_argument("invalid capacity override for frame " + frame);
    }
  }
  std::unordered_set<std::string> names;
  for (const auto & [child, parent] : options.direct_writers) {
    if (!detail::valid_frame_name(child) || !detail::valid_frame_name(parent) || child == parent) {
      throw std::invalid_argument("invalid configured direct edge for " + child);
    }
    names.insert(child);
    names.insert(parent);
  }
  std::unordered_set<std::string> checked_children;
  for (const auto & edge : options.direct_writers) {
    std::unordered_set<std::string> path;
    for (auto current = options.direct_writers.find(edge.first);
      current != options.direct_writers.end() && !checked_children.count(current->first);
      current = options.direct_writers.find(current->second))
    {
      if (!path.insert(current->first).second) {
        throw std::invalid_argument("cycle in configured direct edges");
      }
    }
    checked_children.merge(path);
  }
  if (options.preallocate_configured) {
    for (const auto & entry : options.capacities) {names.insert(entry.first);}
  }
  if (names.size() > options.max_frames) {
    throw std::invalid_argument("configured rings exceed registry.max_frames");
  }
  const auto queues = check_queues(options, page_size);
  if (options.max_shm_bytes) {
    std::uint64_t bytes = queues + registry_backing(options.max_frames, page_size);
    if (options.preallocate_configured) {
      for (const auto & [child, capacity] : options.capacities) {
        if (!options.direct_writers.count(child)) {
          bytes += reserved_size(ring_size(capacity), page_size);
        }
      }
    }
    if (!options.direct_writers.empty()) {
      bytes += reserved_size(detail::DirectControls::size(options.direct_writers.size()), page_size);
      for (const auto & edge : options.direct_writers) {
        bytes += reserved_size(ring_size(child_capacity(options, edge.first)), page_size);
      }
    }
    if (bytes > options.max_shm_bytes) {
      throw std::invalid_argument("buffer.max_shm_bytes is smaller than the startup reservation");
    }
  }
  return options;
}
}  // namespace detail
}  // namespace shm_tf
