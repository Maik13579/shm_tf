// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the private single-writer synchronization for registry updates.

#pragma once

#include "tf2_shm_core/graph.hpp"

namespace tf2_shm::detail
{
class RegistryOwner
{
public:
  explicit RegistryOwner(const WriterOptions & options);
  ~RegistryOwner();

  /// Publish discovery after the writer finishes initializing its registry.
  void start() noexcept;
  void begin() noexcept;
  void publish(const FrameInfo & frame) noexcept;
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
