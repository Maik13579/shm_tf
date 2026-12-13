// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "tf2_shm_core/registry.hpp"

#include <memory>
#include <string_view>

namespace tf2_shm
{
namespace detail {class DirectWriterCache;}

/// Claims the append side of a configured dynamic ring. The GraphWriter owns its lifetime.
/// Serialize operations on a handle. Open a new handle after the listener is replaced.
class DirectRingWriter
{
public:
  /// Open once, outside the publishing loop. A held claim or reset reports EBUSY.
  /// An unavailable instance reports ENOENT. An unconfigured edge is invalid_argument.
  DirectRingWriter(const NamespaceOptions & options, std::string_view parent, std::string_view child);
  ~DirectRingWriter();
  DirectRingWriter(const DirectRingWriter &) = delete;
  DirectRingWriter & operator=(const DirectRingWriter &) = delete;

  /// Append a parent-from-child pose. A reset in progress reports busy.
  InsertStatus insert(Timestamp timestamp, const Pose & pose);

private:
  friend class detail::DirectWriterCache;
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace tf2_shm
