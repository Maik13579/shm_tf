// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <tf2_shm_core/registry.hpp>

#include <map>
#include <vector>

namespace relay
{
struct Edge
{
  std::string parent, child;
};

struct Host
{
  std::string name;
  uint32_t address{};  // IPv4 in network byte order
  tf2_shm::NamespaceOptions space;
  std::vector<Edge> exports;
  std::map<std::string, std::string> direct;  // Local producers, including private rings.
};

struct Config
{
  uint16_t port{};
  std::map<std::string, Host> hosts;
};

Config load(const std::string & path);
std::string reservations(const Config & config, const Host & local);
void run(const Config & config, const Host & local, int signals);

// Single owner for sockets, signal and event descriptors.
class Fd
{
public:
  explicit Fd(int fd = -1) noexcept : fd_(fd) {}
  Fd(const Fd &) = delete;
  Fd & operator=(const Fd &) = delete;
  ~Fd();
  void reset(int fd = -1);
  int get() const {return fd_;}

private:
  int fd_;
};
}  // namespace relay
