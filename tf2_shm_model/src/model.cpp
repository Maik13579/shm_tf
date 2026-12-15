// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "parsers.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace tf2_shm
{
namespace
{
using namespace model_detail;
using Parser = Updates (*)(const std::string &);

Parser parser(std::string format)
{
  std::transform(format.begin(), format.end(), format.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  if (format == "yml") {format = "yaml";}
#if TF2_SHM_MODEL_WITH_URDF
  if (format == "urdf") {return parse_urdf;}
#endif
#if TF2_SHM_MODEL_WITH_YAML
  if (format == "yaml") {return parse_yaml;}
#endif
#if TF2_SHM_MODEL_WITH_JSON
  if (format == "json") {return parse_json;}
#endif
  return nullptr;
}

void check_name(const std::string & name)
{
  if (name.empty() || name.front() == '/' || name.size() >= frame_name_bytes ||
    name.find('\0') != std::string::npos)
  {
    throw std::invalid_argument("Invalid model frame name '" + name + "'");
  }
}

// Include existing writer edges when applying a model. A fixed edge can close
// a cycle through a direct writer even if the files themselves form a tree.
void validate(const Updates & updates, const Graph & graph = {})
{
  std::unordered_map<std::string, std::string> parents;
  for (const auto & edge : updates) {
    parents.emplace(edge.child, edge.parent);
  }
  for (const auto & frame : graph.frames) {
    if (!frame.has_buffer) {continue;}
    const auto & parent = graph.frames.at(frame.parent - 1).name;
    const auto entry = parents.emplace(frame.name, parent);
    if (!entry.second && (!frame.is_static || entry.first->second != parent)) {
      throw std::invalid_argument("Model conflicts with existing frame '" + frame.name + "'");
    }
  }

  // Follow each child-to-root path once without recursion, including long chains.
  std::unordered_set<std::string> done;
  for (const auto & edge : updates) {
    std::unordered_set<std::string> path;
    for (auto it = parents.find(edge.child); it != parents.end() && !done.count(it->first);
      it = parents.find(it->second))
    {
      if (!path.insert(it->first).second) {
        throw std::invalid_argument("Cycle through model frame '" + it->first + "'");
      }
    }
    done.insert(path.begin(), path.end());
  }
}
}  // namespace

Model::Model(std::vector<TransformUpdate> transforms)
{
  // Resolve overrides before checking topology or writing any samples. Keep
  // each child's original slot so unrelated frames retain their order.
  std::unordered_map<std::string, std::size_t> child_indices;
  transforms_.reserve(transforms.size());
  for (auto & edge : transforms) {
    check_name(edge.parent);
    check_name(edge.child);
    auto pose = edge.pose;
    if (!edge.is_static || !pose.normalize()) {
      throw std::invalid_argument("Invalid static pose for '" + edge.child + "'");
    }
    const auto [slot, inserted] = child_indices.emplace(edge.child, transforms_.size());
    if (inserted) {
      transforms_.push_back(std::move(edge));
    } else {
      transforms_[slot->second] = std::move(edge);
    }
  }
  validate(transforms_);
}

bool Model::supports(const std::string & format)
{
  return parser(format) != nullptr;
}

Model Model::from_string(const std::string & text, const std::string & format,
  const std::string & frame_prefix)
{
  auto parse = parser(format);
  if (!parse) {
    throw std::invalid_argument("Unknown or disabled model format '" + format + "'");
  }
  if (text.find('\0') != std::string::npos) {
    throw std::invalid_argument("Model text contains a null byte");
  }
  auto updates = parse(text);
  if (!frame_prefix.empty()) {
    for (auto & edge : updates) {
      check_name(edge.parent);
      check_name(edge.child);
      edge.parent = frame_prefix + edge.parent;
      edge.child = frame_prefix + edge.child;
    }
  }
  return Model(std::move(updates));
}

Model Model::from_file(const std::string & path, const std::string & frame_prefix)
{
  const auto ext = std::filesystem::path(path).extension().string();
  if (ext.empty() || !supports(ext.substr(1))) {
    throw std::invalid_argument("Unknown or disabled model extension for '" + path + "'");
  }
  std::ifstream input(path);
  if (!input) {throw std::invalid_argument("Cannot open model file '" + path + "'");}
  std::ostringstream data;
  data << input.rdbuf();
  if (!data) {throw std::invalid_argument("Empty or unreadable model file '" + path + "'");}
  try {
    return from_string(data.str(), ext.substr(1), frame_prefix);
  } catch (const std::invalid_argument & error) {
    throw std::invalid_argument(path + ": " + error.what());
  }
}

Model Model::from_files(const std::vector<std::string> & paths, const std::string & frame_prefix)
{
  std::vector<TransformUpdate> combined;
  for (const auto & path : paths) {
    auto next = from_file(path, frame_prefix);
    for (auto & edge : next.transforms_) {combined.push_back(std::move(edge));}
  }
  return Model(std::move(combined));
}

void Model::merge(const Model & other)
{
  auto combined = transforms_;
  combined.insert(combined.end(), other.transforms_.begin(), other.transforms_.end());
  *this = Model(std::move(combined));
}

void Model::add(const std::string & parent, const std::string & child, const Pose & pose)
{
  merge(Model({{parent, child, 0, pose, true}}));
}

ModelWriteError::ModelWriteError(const std::string & child, InsertStatus reason)
: std::runtime_error("Cannot store model frame '" + child + "': " +
    (reason == InsertStatus::registry_full ? "registry full" :
    reason == InsertStatus::shm_budget_exceeded ? "shared memory budget exceeded" :
    "writer rejected transform")), status(reason)
{}

void Model::apply(GraphWriter & writer) const
{
  if (transforms_.empty()) {return;}
  validate(transforms_, writer.graph());
  const auto results = writer.insert_batch(transforms_);
  for (std::size_t i = 0; i < results.size(); ++i) {
    if (results[i].error) {std::rethrow_exception(results[i].error);}
    const auto status = results[i].result.status;
    if (status != InsertStatus::accepted && status != InsertStatus::duplicate) {
      throw ModelWriteError(transforms_[i].child, status);
    }
  }
}
}  // namespace tf2_shm
