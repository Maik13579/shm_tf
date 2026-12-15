// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string_view>

namespace server
{
namespace
{
// Validate key names before reading values. A typo in a reservation must
// never silently start an owner with a different set of writers.
void mapping(const YAML::Node & node, const std::string & path,
  std::initializer_list<std::string_view> allowed = {})
{
  if (!node.IsMap()) {throw std::invalid_argument(path + " must be a mapping");}
  std::set<std::string> seen;
  for (const auto & pair : node) {
    const auto key = pair.first.as<std::string>();
    if (!pair.first.IsScalar() || key.empty() || !seen.insert(key).second) {
      throw std::invalid_argument("Invalid or duplicate key in " + path + ": " + key);
    }
    if (allowed.size() && std::find(allowed.begin(), allowed.end(), key) == allowed.end()) {
      throw std::invalid_argument("Unknown setting " + path + "." + key);
    }
  }
}

template<typename T>
void read(const YAML::Node & node, const char * key, T & value)
{
  if (node[key]) {
    if (!node[key].IsScalar()) {throw std::invalid_argument(std::string("Invalid ") + key);}
    value = node[key].as<T>();
  }
}

std::vector<std::string> strings(const YAML::Node & list, const std::string & key)
{
  if (!list.IsSequence()) {throw std::invalid_argument(key + " must be a list");}
  std::vector<std::string> values;
  for (const auto & item : list) {
    if (!item.IsScalar() || item.Scalar().empty() || item.Scalar().find('\0') != std::string::npos) {
      throw std::invalid_argument("Invalid entry in " + key);
    }
    values.push_back(item.Scalar());
  }
  return values;
}

void buffer_options(const YAML::Node & buffer, tf2_shm::WriterOptions & options)
{
  mapping(buffer, "buffer", {"max_frames", "default_capacity", "max_shm_bytes",
    "preallocate_configured", "capacities", "direct_writers", "transform_writers"});
  read(buffer, "max_frames", options.max_frames);
  read(buffer, "default_capacity", options.default_capacity);
  read(buffer, "max_shm_bytes", options.max_shm_bytes);
  read(buffer, "preallocate_configured", options.preallocate_configured);
  if (const auto capacities = buffer["capacities"]) {
    mapping(capacities, "buffer.capacities");
    for (const auto & entry : capacities) {
      options.capacities.emplace(entry.first.Scalar(), entry.second.as<std::uint32_t>());
    }
  }
  if (const auto direct = buffer["direct_writers"]) {
    mapping(direct, "buffer.direct_writers");
    for (const auto & edge : direct) {
      if (!edge.second.IsScalar()) {
        throw std::invalid_argument("Expected a parent for " + edge.first.Scalar());
      }
      options.direct_writers.emplace(edge.first.Scalar(), edge.second.Scalar());
    }
  }
  if (const auto queues = buffer["transform_writers"]) {
    mapping(queues, "buffer.transform_writers");
    for (const auto & entry : queues) {
      const auto name = entry.first.Scalar();
      const auto spec = entry.second;
      mapping(spec, "buffer.transform_writers." + name,
        {"child_prefixes", "queue_capacity", "ring_capacity", "max_children"});
      auto & queue = options.transform_writers[name];
      queue.child_prefixes = strings(spec["child_prefixes"], name + ".child_prefixes");
      read(spec, "queue_capacity", queue.queue_capacity);
      read(spec, "ring_capacity", queue.ring_capacity);
      read(spec, "max_children", queue.max_children);
    }
  }
}
}  // namespace

Config load(const std::filesystem::path & path)
{
  const auto documents = YAML::LoadAllFromFile(path.string());
  if (documents.size() != 1) {throw std::invalid_argument("Expected one YAML document");}
  const auto root = documents.front();
  mapping(root, "config", {"common", "buffer", "model"});
  Config config;
  if (const auto common = root["common"]) {
    mapping(common, "common", {"domain_id", "shm_namespace", "shm_prefix"});
    read(common, "shm_namespace", config.options.shm_namespace);
    read(common, "shm_prefix", config.options.shm_prefix);
    if (common["domain_id"]) {config.options.domain_id = common["domain_id"].as<std::uint64_t>();}
  }
  if (root["buffer"]) {buffer_options(root["buffer"], config.options);}
  if (const auto model = root["model"]) {
    mapping(model, "model", {"files", "frame_prefix"});
    std::string prefix;
    read(model, "frame_prefix", prefix);
    auto files = strings(model["files"], "model.files");
    for (auto & file : files) {file = (path.parent_path() / file).string();}
    // Parse before claiming the namespace. Model::apply also checks the
    // configured graph, including cycles through direct reservations.
    config.model = tf2_shm::Model::from_files(files, prefix);
  }
  return config;
}
}  // namespace server
