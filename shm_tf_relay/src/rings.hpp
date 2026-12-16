// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "relay.hpp"

#include <shm_tf_core/buffer.hpp>
#include <shm_tf_core/direct_ring_writer.hpp>
#include <shm_tf_core/transform_writer.hpp>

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
  void start(std::vector<shm_tf::Notification> watches);

private:
  void watch(std::vector<shm_tf::Notification> watches);
  void signal() const;
  int event_;
  std::atomic<uint32_t> stopping_{0};
  std::vector<std::thread> threads_;
};

struct Source
{
  std::unique_ptr<shm_tf::RingReader> ring;
  shm_tf::FrameId parent{};
  bool disabled{};
  std::string child;  // Empty for the fixed, index-addressed exports.
};

struct Import
{
  std::string child;
  std::unique_ptr<shm_tf::DirectRingWriter> writer;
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
  void receive(const Host & peer, size_t index, const shm_tf::Sample & sample);
  bool receive(const Host & peer, std::string_view parent, std::string_view child,
    const shm_tf::Sample & sample);
  const std::string * parent(shm_tf::FrameId id) const
  {
    return id && id < names_.size() ? &names_[id] : nullptr;
  }

private:
  const Host & host_;
  shm_tf::Buffer buffer_;
  shm_tf::Buffer::GraphVersion version_;
  bool deferred_{};
  std::map<std::string, std::vector<Import>> imports_;
  std::vector<Source> sources_;
  std::vector<std::string> names_;
  std::set<shm_tf::FrameId> discovered_;
  std::vector<shm_tf::QueueMonitor> monitors_;
  std::unique_ptr<shm_tf::TransformWriter> incoming_;
  uint64_t refused_{};
  std::chrono::steady_clock::time_point next_warning_{};
  Fd event_;
  Watcher watcher_;  // Join before releasing mappings or closing the event fd.
};
}  // namespace relay
