// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdexcept>
#include <string>
#include <vector>

#include "tf2_shm_core/graph.hpp"

namespace tf2_shm
{
/// A writer rejected an update after model validation.
class ModelWriteError : public std::runtime_error
{
public:
  ModelWriteError(const std::string & child, InsertStatus reason);
  InsertStatus status;
};

/// Ordered, validated fixed edges. Parsing never accesses shared memory.
class Model
{
public:
  Model() = default;
  explicit Model(std::vector<TransformUpdate> transforms);

  /// Format names are urdf, yaml (or yml) and json, case insensitive.
  static bool supports(const std::string & format);
  static Model from_string(const std::string & text, const std::string & format,
    const std::string & frame_prefix = {});
  static Model from_file(const std::string & path, const std::string & frame_prefix = {});
  /// Read in order. Only the last definition of each child is published.
  static Model from_files(const std::vector<std::string> & paths,
    const std::string & frame_prefix = {});

  /// Later definitions replace the entire edge for a child. Reject cycles
  /// without changing either input on error.
  void merge(const Model & other);
  void add(const std::string & parent, const std::string & child, const Pose & pose);
  const std::vector<TransformUpdate> & transforms() const noexcept {return transforms_;}

  /// Check the writer's graph and insert one batch. Identical static poses are harmless.
  /// As with GraphWriter::insert_batch, a storage failure can leave accepted samples.
  void apply(GraphWriter & writer) const;

private:
  std::vector<TransformUpdate> transforms_;
};
}  // namespace tf2_shm
