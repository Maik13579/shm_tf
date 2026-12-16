// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "shm_tf_core/direct_ring_writer.hpp"

#include <unordered_map>

namespace shm_tf::detail
{
/// Reuse claims across sends and reopen them when the listener is replaced.
/// Serialize access. An empty result means there is no configured edge available for this child.
class DirectWriterCache
{
public:
  explicit DirectWriterCache(NamespaceOptions options);
  std::optional<InsertStatus> insert(const std::string & parent, const std::string & child,
    Timestamp timestamp, const Pose & pose);

private:
  struct Entry
  {
    std::string parent;
    std::unique_ptr<DirectRingWriter> writer;
    Deadline retry_at{};
    std::optional<InsertStatus> previous_attempt;
    bool claimed{};
  };

  NamespaceOptions options_;
  std::unordered_map<std::string, Entry> writers_;
};
}  // namespace shm_tf::detail
