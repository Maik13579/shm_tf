// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Format frame metadata for TF2 introspection tools.

#include "buffer_internal.hpp"

#include <iomanip>
#include <sstream>

namespace tf2_shm_ros
{
namespace
{
std::string quote(const std::string & value)
{
  std::ostringstream result;
  result << '"';
  for (const auto character : value) {
    switch (character) {
      case '\\': result << "\\\\"; break;
      case '"': result << "\\\""; break;
      case '\n': result << "\\n"; break;
      case '\r': result << "\\r"; break;
      case '\t': result << "\\t"; break;
      default: result << character; break;
    }
  }
  result << '"';
  return result.str();
}
}  // namespace

std::string Buffer::allFramesAsString() const
{
  const auto entries = native().frameHistory();
  std::ostringstream output;
  for (const auto & entry : entries) {
    if (entry.frame.parent) {
      output << "Frame " << entry.frame.name << " exists with parent " <<
        entries[entry.frame.parent - 1].frame.name << ".\n";
    }
  }
  return output.str();
}

std::string detail::frame_yaml(const tf2_shm::Buffer & buffer, tf2::TimePoint current_time)
{
  const auto entries = buffer.frameHistory();
  std::ostringstream output;
  output << std::fixed << std::setprecision(9);
  for (const auto & [frame, history] : entries) {
    if (!frame.parent) {continue;}
    const auto length = (static_cast<long double>(history.newest) - history.oldest) * 1.0e-9L;
    output << quote(frame.name) << ":\n  parent: " <<
      quote(entries[frame.parent - 1].frame.name) <<
      "\n  broadcaster: 'tf2_shm'\n  rate: " <<
      (length > 0 && history.retained ? (history.retained - 1) / length : 0) <<
      "\n  most_recent_transform: " << history.newest * 1.0e-9L <<
      "\n  oldest_transform: " << history.oldest * 1.0e-9L <<
      "\n  buffer_length: " << length << '\n';
    if (current_time != tf2::TimePointZero && history.retained) {
      output << "  transform_delay: " <<
        (static_cast<long double>(current_time.time_since_epoch().count()) - history.newest) *
        1.0e-9L << '\n';
    }
  }
  auto yaml = output.str();
  return yaml.empty() ? "{}" : yaml;
}

std::string Buffer::allFramesAsYAML(tf2::TimePoint current_time) const
{
  return detail::frame_yaml(native(), current_time);
}

std::string Buffer::_allFramesAsDot(tf2::TimePoint) const
{
  const auto entries = native().frameHistory();
  std::ostringstream output;
  output << "digraph G {\n";
  for (const auto & entry : entries) {
    if (entry.frame.parent) {
      output << "  " << quote(entries[entry.frame.parent - 1].frame.name) << " -> " <<
        quote(entry.frame.name) << ";\n";
    }
  }
  output << "}\n";
  return output.str();
}
}  // namespace tf2_shm_ros
