// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare private frame registry helpers and writer synchronization.

#pragma once

#include "tf2_shm_core/graph.hpp"

#include <stdexcept>
#include <string_view>

namespace tf2_shm::detail
{
std::size_t reserved_size(std::size_t size, std::size_t page_size);
std::size_t registry_backing(std::uint32_t frames, std::size_t page_size);
std::uint32_t child_capacity(const WriterOptions & options, const std::string & child);
WriterOptions checked(WriterOptions options, std::size_t page_size);

inline bool valid_frame_name(std::string_view name)
{
  return !name.empty() && name.size() < frame_name_bytes && name.front() != '/' &&
         name.find('\0') == std::string_view::npos;
}

struct RegistryAbiError : std::runtime_error
{
  explicit RegistryAbiError(std::uint32_t version)
  : std::runtime_error("incompatible frame registry ABI"), found(version) {}

  std::uint32_t found;
};

class RegistryOwner
{
public:
  explicit RegistryOwner(const WriterOptions & options);
  RegistryOwner(const RegistryOwner &) = delete;
  RegistryOwner & operator=(const RegistryOwner &) = delete;
  ~RegistryOwner();

  /// Publish discovery after the writer finishes initializing its registry.
  void start() noexcept;
  void begin() noexcept;
  void publish(const FrameInfo & frame, std::uint32_t static_slot = 0) noexcept;
  void commit(std::uint32_t count) noexcept;
  void heartbeat() noexcept;
  void stop() noexcept;

  const std::string & instance_name() const noexcept {return instance_name_;}
  const RegistryHeader & header() const noexcept {return *header_;}
  bool active() const noexcept;
  void advance_epoch() noexcept;

private:
  struct Lease
  {
    int fd;
    explicit Lease(const std::string & name);
    ~Lease();
  };

  std::string base_, discovery_name_;
  Lease lease_;
  std::uint64_t instance_;
  std::string instance_name_;
  SharedMemory discovery_, registry_;
  DiscoveryHeader * discovery_header_;
  RegistryHeader * header_;
  FrameDescriptor * descriptors_;
  std::int64_t lease_ns_;
  std::uint64_t revision_{0};
};
}  // namespace tf2_shm::detail
