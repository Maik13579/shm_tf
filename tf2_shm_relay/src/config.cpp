// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "relay.hpp"

#include <arpa/inet.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <set>
#include <stdexcept>

namespace relay
{
namespace
{
void keys(const YAML::Node & node, const std::set<std::string> & allowed)
{
  if (!node.IsMap()) {throw std::invalid_argument("Expected a YAML mapping");}
  std::set<std::string> seen;
  for (const auto & pair : node) {
    auto key = pair.first.as<std::string>();
    if (!allowed.count(key) || !seen.insert(key).second) {
      throw std::invalid_argument("Unknown or duplicate key: " + key);
    }
  }
}

std::string frame(const YAML::Node & node)
{
  auto value = node.as<std::string>();
  if (!node.IsScalar() || value.empty() || value.front() == '/' ||
    value.size() >= tf2_shm::frame_name_bytes || value.find('\0') != std::string::npos)
  {
    throw std::invalid_argument("Invalid frame: " + value);
  }
  return value;
}

void apply_space(const YAML::Node & node, tf2_shm::NamespaceOptions & space)
{
  if (!node.IsMap()) {throw std::invalid_argument("Expected a mapping of shared-memory options");}
  if (node["shm_namespace"]) {space.shm_namespace = node["shm_namespace"].as<std::string>();}
  if (node["shm_prefix"]) {space.shm_prefix = node["shm_prefix"].as<std::string>();}
}

void read_frames(const YAML::Node & frames, Host & host,
  std::map<std::string, std::string> & parents)
{
  if (!frames) {return;}  // Receive-only host.
  if (!frames.IsMap()) {throw std::invalid_argument("Expected a frames mapping");}
  // Both endpoints assign identical wire IDs independent of YAML ordering.
  std::map<std::string, std::string> sorted;
  for (const auto & item : frames) {
    const auto child = frame(item.first);
    const auto spec = item.second;
    const bool extended = spec.IsMap();
    if (extended) {
      keys(spec, {"parent", "direct", "export"});
      if (!spec["parent"]) {throw std::invalid_argument("Missing parent for " + child);}
    }
    const auto parent = frame(extended ? spec["parent"] : spec);
    const bool direct = extended && spec["direct"] && spec["direct"].as<bool>();
    const bool publish = !extended || !spec["export"] || spec["export"].as<bool>();
    if (!parents.emplace(child, parent).second) {
      throw std::invalid_argument("Multiple owners for " + child);
    }
    if (direct) {host.direct.emplace(child, parent);}
    if (publish) {sorted.emplace(child, parent);}
  }
  if (sorted.size() > 127) {throw std::invalid_argument("At most 127 exports per host");}
  for (const auto & [child, parent] : sorted) {host.exports.push_back({parent, child});}
}

void read_queues(const YAML::Node & queues, Host & host, std::set<std::string> & prefixes)
{
  if (!queues) {return;}
  if (!queues.IsMap()) {throw std::invalid_argument("Expected a transform_writers mapping");}
  if (host.exports.size() + queues.size() > 127) {
    throw std::invalid_argument("At most 127 fixed exports and dynamic queues combined");
  }
  for (const auto & item : queues) {
    const auto name = item.first.as<std::string>();
    if (name.empty() || name.size() > 48 || name == "relay" || host.queues.count(name) ||
      name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") !=
      std::string::npos)
    {
      throw std::invalid_argument("Invalid, reserved or duplicate queue name: " + name);
    }
    const auto spec = item.second;
    keys(spec, {"child_prefixes", "queue_capacity", "ring_capacity", "max_children"});
    auto & queue = host.queues[name];
    const auto children = spec["child_prefixes"];
    if (!children.IsSequence() || !children.size()) {
      throw std::invalid_argument("Expected nonempty child_prefixes for " + name);
    }
    if (spec["queue_capacity"]) {queue.queue_capacity = spec["queue_capacity"].as<uint32_t>();}
    if (spec["ring_capacity"]) {queue.ring_capacity = spec["ring_capacity"].as<uint32_t>();}
    if (spec["max_children"]) {queue.max_children = spec["max_children"].as<uint32_t>();}
    if (!tf2_shm::valid_capacity(queue.queue_capacity) ||
      (queue.ring_capacity && !tf2_shm::valid_capacity(queue.ring_capacity)))
    {
      throw std::invalid_argument("Invalid capacity for " + name);
    }
    for (const auto & child : children) {
      auto prefix = frame(child);
      if (!prefixes.insert(prefix).second) {
        throw std::invalid_argument("Multiple owners for prefix " + prefix);
      }
      host.prefixes.push_back(prefix);
      queue.child_prefixes.push_back(prefix);
    }
  }
  if (host.prefixes.size() > 255) {throw std::invalid_argument("At most 255 prefixes per host");}
  std::sort(host.prefixes.begin(), host.prefixes.end());
}
}  // namespace

bool Host::owns(std::string_view child) const
{
  // Prefixes never overlap, so only the lexical predecessor can match.
  auto it = std::upper_bound(prefixes.begin(), prefixes.end(), child);
  if (it == prefixes.begin()) {return false;}
  --it;
  return child.substr(0, it->size()) == *it;
}

Config load(const std::string & path)
{
  const auto file = YAML::LoadFile(path);
  tf2_shm::NamespaceOptions defaults;
  if (file["relay"]) {
    keys(file, {"listener", "relay"});
    const auto listener = file["listener"];
    if (listener && listener["common"]) {apply_space(listener["common"], defaults);}
  }
  // Also accept the original standalone file with port and hosts at the root.
  const auto root = file["relay"] ? file["relay"] : file;
  keys(root, {"port", "hosts", "import_queue_capacity"});
  Config config;
  config.port = root["port"] ? root["port"].as<uint16_t>() : 18500;
  if (root["import_queue_capacity"]) {
    config.import_capacity = root["import_queue_capacity"].as<uint32_t>();
    if (!tf2_shm::valid_capacity(config.import_capacity)) {
      throw std::invalid_argument("Invalid import_queue_capacity");
    }
  }
  std::set<std::string> prefixes;
  const auto hosts = root["hosts"];
  if (!config.port || !hosts.IsMap() || hosts.size() < 2) {
    throw std::invalid_argument("Expected a nonzero port and at least two hosts");
  }
  std::map<std::string, std::string> parents;
  std::set<uint32_t> addresses;
  for (const auto & entry : hosts) {
    const auto name = entry.first.as<std::string>();
    const auto node = entry.second;
    keys(node, {"address", "frames", "transform_writers", "shm_namespace", "shm_prefix", "domain_id"});
    if (name.empty() || name.size() > 255 || config.hosts.count(name)) {
      throw std::invalid_argument("Invalid or duplicate host: " + name);
    }
    auto & host = config.hosts[name];
    host.name = name;
    const auto address = node["address"].as<std::string>();
    if (inet_pton(AF_INET, address.c_str(), &host.address) != 1 || !host.address ||
      !addresses.insert(host.address).second)
    {
      throw std::invalid_argument("Expected a unique IPv4 address for " + name);
    }
    host.space = defaults;
    if (node["domain_id"]) {host.space.domain_id = node["domain_id"].as<uint64_t>();}
    apply_space(node, host.space);
    tf2_shm::namespace_base(host.space);
    read_frames(node["frames"], host, parents);
    read_queues(node["transform_writers"], host, prefixes);
  }
  for (auto it = prefixes.begin(); it != prefixes.end(); ++it) {
    const auto next = std::next(it);
    const auto fixed = parents.lower_bound(*it);
    if ((next != prefixes.end() && next->compare(0, it->size(), *it) == 0) ||
      (fixed != parents.end() && fixed->first.compare(0, it->size(), *it) == 0))
    {
      throw std::invalid_argument("Overlapping ownership for prefix " + *it);
    }
  }
  for (const auto & edge : parents) {
    auto it = parents.find(edge.second);
    for (size_t n = 0; it != parents.end(); ++n) {
      if (n >= parents.size()) {throw std::invalid_argument("Cycle involving " + edge.first);}
      it = parents.find(it->second);
    }
  }
  return config;
}

// Expose the exact claims required by a local graph owner without opening
// sockets or shared memory. The launch file can use the same validated plan.
std::string reservations(const Config & config, const Host & local)
{
  auto writers = local.direct;
  auto queues = local.queues;
  for (const auto & [name, peer] : config.hosts) {
    if (name == local.name) {continue;}
    for (const auto & edge : peer.exports) {writers.emplace(edge.child, edge.parent);}
    if (!peer.prefixes.empty()) {
      auto & input = queues["relay"];
      input.queue_capacity = config.import_capacity;
      input.child_prefixes.insert(input.child_prefixes.end(), peer.prefixes.begin(), peer.prefixes.end());
    }
  }
  YAML::Emitter out;
  out << YAML::BeginMap << YAML::Key << "shm_namespace" << YAML::Value
      << YAML::DoubleQuoted << local.space.shm_namespace << YAML::Key << "shm_prefix"
      << YAML::Value << YAML::DoubleQuoted << local.space.shm_prefix;
  if (local.space.domain_id) {
    out << YAML::Key << "domain_id" << YAML::Value << *local.space.domain_id;
  }
  out << YAML::Key << "direct_writers" << YAML::Value << YAML::BeginMap;
  for (const auto & [child, parent] : writers) {
    out << YAML::Key << YAML::DoubleQuoted << child << YAML::Value << YAML::DoubleQuoted << parent;
  }
  out << YAML::EndMap;
  if (!queues.empty()) {
    out << YAML::Key << "transform_writers" << YAML::Value << YAML::BeginMap;
    for (const auto & [name, queue] : queues) {
      out << YAML::Key << YAML::DoubleQuoted << name << YAML::Value << YAML::BeginMap
          << YAML::Key << "child_prefixes" << YAML::Value << YAML::BeginSeq;
      for (const auto & prefix : queue.child_prefixes) {out << YAML::DoubleQuoted << prefix;}
      out << YAML::EndSeq << YAML::Key << "queue_capacity" << YAML::Value << queue.queue_capacity
          << YAML::Key << "ring_capacity" << YAML::Value << queue.ring_capacity
          << YAML::Key << "max_children" << YAML::Value << queue.max_children << YAML::EndMap;
    }
    out << YAML::EndMap;
  }
  out << YAML::EndMap;
  return out.c_str();
}
}  // namespace relay
