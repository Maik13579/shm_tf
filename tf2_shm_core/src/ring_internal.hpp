// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "tf2_shm_core/ring.hpp"

namespace tf2_shm::detail
{
struct StaticRingLocation
{
  std::uint32_t page;
  std::uint32_t offset;
};

std::size_t system_page_size();
StaticRingLocation static_ring_location(std::uint32_t slot, std::size_t page_size) noexcept;
std::string static_page_object(const std::string & base, std::uint32_t page);

struct WritableRing
{
  RingHeader * header;
  SampleMetadata * metadata;
  SamplePayload * payload;

  RingView view() const noexcept {return {header, metadata, payload};}
};

InsertStatus append_sample(WritableRing ring, std::uint64_t & sequence, Sample & previous,
  const Sample & sample, bool * overwritten = nullptr);
}  // namespace tf2_shm::detail
