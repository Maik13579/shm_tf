// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Define the discovery and registry layouts shared across processes.

#pragma once

#include "tf2_shm_core/ring.hpp"

#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace tf2_shm
{
inline constexpr std::uint64_t discovery_magic = 0x54463253484d4431ULL;
inline constexpr std::uint64_t registry_magic = 0x54463253484d4731ULL;
inline constexpr std::uint32_t registry_abi_version = 2;
inline constexpr std::uint64_t online_bit = UINT64_C(1) << 63;
inline constexpr std::size_t frame_name_bytes = 256;
inline constexpr std::uint32_t max_registry_frames = 1048576;

/// Identify a namespace. Use the same values for its writer and readers.
struct NamespaceOptions
{
  /// Unset reads ROS_DOMAIN_ID at construction and defaults to zero.
  std::optional<std::uint64_t> domain_id;
  std::string shm_namespace{"default"};
  std::string shm_prefix{"tf2_shm"};
};

/// Stable object containing the current listener token and its wake counter.
struct alignas(64) DiscoveryHeader
{
  std::atomic<std::uint64_t> magic{0};
  std::uint32_t abi{abi_version};
  std::atomic<std::uint64_t> state{0};  // packed instance and online bit
  std::atomic<std::uint32_t> notification{0};
};

/// Per-instance registry state. The clock epoch changes when dynamic histories reset.
struct alignas(64) RegistryHeader
{
  std::atomic<std::uint64_t> magic{0};
  std::uint32_t abi{registry_abi_version};
  std::uint32_t max_frames{};
  std::uint64_t instance{};
  std::atomic<std::uint64_t> revision{0};  // even when stable, odd during a transaction
  std::atomic<std::int64_t> alive_until_ns{0};
  std::atomic<std::uint32_t> frame_count{0};
  std::atomic<std::uint32_t> notification{0};
  std::atomic<std::uint64_t> epoch{0};
  std::atomic<std::uint64_t> last_existing_frame_change{0};
};

/// Registry entry indexed by frame ID. The name is immutable after publication.
struct alignas(64) FrameDescriptor
{
  char name[frame_name_bytes]{};
  std::atomic<std::uint64_t> version{0};
  std::atomic<FrameId> parent{invalid_frame};
  std::atomic<std::uint32_t> capacity{0};  // zero until a ring exists
  std::atomic<std::uint32_t> is_static{0};
  std::atomic<std::uint32_t> static_slot{0};  // One-based index into the packed static rings.
};

static_assert(sizeof(DiscoveryHeader) == 64 && sizeof(RegistryHeader) == 64);
static_assert(sizeof(FrameDescriptor) == 320 && alignof(FrameDescriptor) == 64);

std::string namespace_base(const NamespaceOptions & options);
std::string instance_base(const std::string & base, std::uint64_t instance);
std::string frame_object(const std::string & instance_base, FrameId frame);
std::size_t registry_size(std::uint32_t max_frames) noexcept;
std::int64_t monotonic_now_ns() noexcept;

namespace detail
{
struct RegistryMapping
{
  SharedMemory mapping;
  const RegistryHeader * header;
  const FrameDescriptor * descriptors;
  const std::size_t page_size;

  RegistryMapping(const std::string & instance_base, std::uint64_t instance, bool prefault);
  // The returned mapping remains alive as long as this registry instance does.
  const SharedMemory & static_page(const std::string & name, bool prefault) const;

private:
  mutable std::mutex static_pages_mutex_;
  mutable std::unordered_map<std::string, SharedMemory> static_pages_;
};

/// Wait for the first atomic link of the stable discovery object.
WaitStatus wait_for_discovery(const std::string & name, Deadline deadline, int stop_fd = -1,
  int interrupt_fd = -1);
}  // namespace detail
}  // namespace tf2_shm
