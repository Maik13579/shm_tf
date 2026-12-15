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
  std::string bytes = host.prefixes.empty() ? "TFR1" : "TFR2";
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
  if (!host.prefixes.empty()) {
    bytes.push_back(static_cast<char>(host.prefixes.size()));
    for (const auto & prefix : host.prefixes) {field(prefix);}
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

// A dynamic record carries names because frame IDs are local to each owner.
// Keep the numeric payload identical to a fixed record.
constexpr unsigned char dynamic_id = 255;
constexpr size_t dynamic_header = sample_size + 2;

inline void append_dynamic(std::string & out, const tf2_shm::Sample & sample,
  const std::string & parent, const std::string & child)
{
  append(out, dynamic_id - 1, sample);
  out.push_back(static_cast<char>(parent.size()));
  out.push_back(static_cast<char>(child.size()));
  out += parent;
  out += child;
}

struct Names
{
  std::string_view parent, child;
};

enum class Parse {incomplete, invalid, complete};

inline Parse names(std::string_view record, Names & result)
{
  if (record.size() < dynamic_header) {return Parse::incomplete;}
  const auto parent = static_cast<unsigned char>(record[sample_size]);
  const auto child = static_cast<unsigned char>(record[sample_size + 1]);
  if (!parent || !child) {return Parse::invalid;}
  if (record.size() < dynamic_header + parent + child) {return Parse::incomplete;}
  result = {record.substr(dynamic_header, parent), record.substr(dynamic_header + parent, child)};
  return Parse::complete;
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
