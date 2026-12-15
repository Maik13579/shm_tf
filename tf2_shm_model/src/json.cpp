// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "fields.hpp"

#include <nlohmann/json.hpp>
#include <unordered_set>

namespace tf2_shm::model_detail
{
namespace
{
using Json = nlohmann::json;

template<std::size_t N>
std::array<double, N> numbers(const Json & value)
{
  if (!value.is_array() || value.size() != N) {
    throw std::invalid_argument("Expected an array of " + std::to_string(N) + " numbers");
  }
  std::array<double, N> result;
  for (std::size_t i = 0; i < N; ++i) {
    if (!value[i].is_number()) {throw std::invalid_argument("Expected a numeric value");}
    result[i] = value[i].get<double>();
  }
  return result;
}
}  // namespace

Updates parse_json(const std::string & text)
{
  try {
    // The default JSON object parser silently keeps the last repeated key.
    std::vector<std::unordered_set<std::string>> keys;
    const auto doc = Json::parse(text, [&](int, Json::parse_event_t event, Json & value) {
        if (event == Json::parse_event_t::object_start) {keys.emplace_back();}
        if (event == Json::parse_event_t::object_end) {keys.pop_back();}
        if (event == Json::parse_event_t::key && !keys.back().insert(value.get<std::string>()).second) {
          throw std::invalid_argument("Duplicate JSON field " + value.dump());
        }
        return true;
      });
    if (!doc.is_object() || doc.size() != 1 || !doc.at("static_transforms").is_array()) {
      throw std::invalid_argument("Expected a JSON object with a static_transforms array");
    }
    Updates updates;
    for (const auto & edge : doc.at("static_transforms")) {
      if (!edge.is_object()) {throw std::invalid_argument("Expected a transform object");}
      Fields fields;
      for (const auto & [key, value] : edge.items()) {
        if (key == "parent") {fields.parent = value.get<std::string>();}
        else if (key == "child") {fields.child = value.get<std::string>();}
        else if (key == "xyz") {fields.xyz = numbers<3>(value);}
        else {
          fields.rotation(key, value.size(),
            [&] {return numbers<3>(value);},
            [&] {return numbers<4>(value);});
        }
      }
      updates.push_back(fields.update());
    }
    return updates;
  } catch (const Json::exception & error) {
    throw std::invalid_argument(std::string("Invalid model JSON: ") + error.what());
  }
}
}  // namespace tf2_shm::model_detail
