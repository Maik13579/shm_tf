// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "relay.hpp"

#include <tf2_shm_core/buffer.hpp>
#include <tf2_shm_core/direct_ring_writer.hpp>
#include <tf2_shm_core/transform_writer.hpp>

#include <set>

#include <thread>

namespace relay
{
// The watcher only signals the socket loop. Each peer reads from the shared
// rings at its own sequence cursor, without an unbounded queue of changes.
class Watcher
{
public:
  explicit Watcher(int event) : event_(event) {}
  ~Watcher() {stop();}
  void stop();
  void start(std::vector<tf2_shm::Notification> watches);

private:
  void watch(std::vector<tf2_shm::Notification> watches);
  void signal() const;
  int event_;
  std::atomic<uint32_t> stopping_{0};
  std::vector<std::thread> threads_;
};

struct Source
{
  std::unique_ptr<tf2_shm::RingReader> ring;
  tf2_shm::FrameId parent{};
  bool disabled{};
  std::string child;  // Empty for the fixed, index-addressed exports.
};

struct Import
{
  std::string child;
  std::unique_ptr<tf2_shm::DirectRingWriter> writer;
  uint64_t rejected{};
  std::chrono::steady_clock::time_point next_warning{};
};

// Created once per local graph instance. Only the socket loop writes imports.
class Rings
{
public:
  Rings(const Config & config, const Host & host);
  ~Rings();
  bool refresh();
  int event() const {return event_.get();}
  const std::vector<Source> & sources() const {return sources_;}
  void receive(const Host & peer, size_t index, const tf2_shm::Sample & sample);
  bool receive(const Host & peer, std::string_view parent, std::string_view child,
    const tf2_shm::Sample & sample);
  const std::string * parent(tf2_shm::FrameId id) const
  {
    return id && id < names_.size() ? &names_[id] : nullptr;
  }

private:
  const Host & host_;
  tf2_shm::Buffer buffer_;
  tf2_shm::Buffer::GraphVersion version_;
  bool deferred_{};
  std::map<std::string, std::vector<Import>> imports_;
  std::vector<Source> sources_;
  std::vector<std::string> names_;
  std::set<tf2_shm::FrameId> discovered_;
  std::vector<tf2_shm::QueueMonitor> monitors_;
  std::unique_ptr<tf2_shm::TransformWriter> incoming_;
  uint64_t refused_{};
  std::chrono::steady_clock::time_point next_warning_{};
  Fd event_;
  Watcher watcher_;  // Join before releasing mappings or closing the event fd.
};
}  // namespace relay
