// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "relay.hpp"

#include <endian.h>

#include <cstring>
#include <limits>

namespace relay::wire
{
// The greeting maps wire IDs to names once per connection. Comparing the
// complete expected greeting also catches differently configured peers.
inline std::string hello(const Host & host)
{
  std::string bytes = "TFR1";
  auto field = [&](const std::string & value) {
      bytes.push_back(static_cast<char>(value.size()));
      bytes.append(value);
    };
  field(host.name);
  bytes.push_back(static_cast<char>(host.exports.size()));
  for (const auto & edge : host.exports) {
    field(edge.parent);
    field(edge.child);
  }
  return bytes;
}

// One byte for the sender's edge index (1..127), followed by an int64
// timestamp, XYZ and XYZW. A zero ID alone is a heartbeat.
constexpr size_t sample_size = 65;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

inline void append(std::string & out, size_t index, const tf2_shm::Sample & sample)
{
  out.push_back(static_cast<char>(index + 1));
  auto put = [&](const auto & value) {
      uint64_t bits;
      static_assert(sizeof(value) == sizeof(bits));
      std::memcpy(&bits, &value, sizeof(bits));
      bits = htobe64(bits);
      out.append(reinterpret_cast<const char *>(&bits), sizeof(bits));
    };
  put(sample.timestamp);
  for (int i = 0; i < 3; ++i) {put(sample.pose.translation[i]);}
  for (int i = 0; i < 4; ++i) {put(sample.pose.rotation.coeffs()[i]);}
}

inline tf2_shm::Sample decode(const char * data)
{
  ++data;
  auto get = [&](auto & value) {
      uint64_t bits;
      std::memcpy(&bits, data, sizeof(bits));
      data += sizeof(bits);
      bits = be64toh(bits);
      std::memcpy(&value, &bits, sizeof(bits));
    };
  tf2_shm::Sample sample;
  get(sample.timestamp);
  for (int i = 0; i < 3; ++i) {get(sample.pose.translation[i]);}
  for (int i = 0; i < 4; ++i) {get(sample.pose.rotation.coeffs()[i]);}
  return sample;
}
}  // namespace relay::wire
