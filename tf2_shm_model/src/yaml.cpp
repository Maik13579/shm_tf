// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "fields.hpp"

#include <unordered_set>
#include <yaml-cpp/yaml.h>

namespace tf2_shm::model_detail
{
Updates parse_yaml(const std::string & text)
{
  try {
    const auto docs = YAML::LoadAll(text);
    if (docs.size() != 1 || !docs.front().IsMap() || docs.front().size() != 1 ||
      !docs.front()["static_transforms"].IsSequence())
    {
      throw std::invalid_argument("Expected one YAML document with a static_transforms list");
    }
    Updates updates;
    for (const auto & edge : docs.front()["static_transforms"]) {
      if (!edge.IsMap()) {throw std::invalid_argument("Expected a transform mapping");}
      Fields fields;
      std::unordered_set<std::string> seen;
      for (const auto & pair : edge) {
        const auto key = pair.first.as<std::string>();
        const auto & value = pair.second;
        if (!seen.insert(key).second || value.IsNull()) {
          throw std::invalid_argument("Duplicate or null field '" + key + "'");
        }
        if (key == "parent") {fields.parent = value.as<std::string>();}
        else if (key == "child") {fields.child = value.as<std::string>();}
        else if (key == "xyz") {fields.xyz = value.as<std::array<double, 3>>();}
        else {
          fields.rotation(key, value.size(),
            [&] {return value.as<std::array<double, 3>>();},
            [&] {return value.as<std::array<double, 4>>();});
        }
      }
      updates.push_back(fields.update());
    }
    return updates;
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(std::string("Invalid model YAML: ") + error.what());
  }
}
}  // namespace tf2_shm::model_detail
