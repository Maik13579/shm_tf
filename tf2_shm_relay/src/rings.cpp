// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "rings.hpp"

#include <sys/eventfd.h>

#include <iostream>
#include <stdexcept>
#include <system_error>

using namespace std::chrono_literals;
using namespace tf2_shm;

namespace relay
{
void Watcher::stop()
{
  stopping_.store(1);
  wake_all(stopping_);
  for (auto & thread : threads_) {thread.join();}
  threads_.clear();
}

void Watcher::signal() const
{
  while (eventfd_write(event_, 1) < 0 && errno == EINTR) {}
}

void Watcher::start(std::vector<Notification> watches)
{
  if (watches.empty()) {return;}
  stopping_.store(0);
  // One persistent waiter per ring on kernels without vector futex waits.
  // Avoid creating and cancelling a set of helper threads on every sample.
  if (wait_many(watches.data(), watches.size(), std::chrono::steady_clock::now()) ==
    WaitStatus::unsupported)
  {
    for (auto w : watches) {
      threads_.emplace_back([this, w]() mutable {
          while (!stopping_.load()) {
            if (wait(w, std::chrono::steady_clock::now() + 200ms) == WaitStatus::error) {
              std::this_thread::sleep_for(10ms);
            }
            auto next = observe(*w.counter);
            if (next.observed != w.observed) {w = next; signal();}
          }
        });
    }
  } else {
    watches.push_back(observe(stopping_));
    threads_.emplace_back(&Watcher::watch, this, std::move(watches));
  }
}

void Watcher::watch(std::vector<Notification> watches)
{
  while (!stopping_.load()) {
    const auto status = wait_many(watches.data(), watches.size(),
        std::chrono::steady_clock::now() + 10s);
    if (status == WaitStatus::timeout) {continue;}
    if (status == WaitStatus::error || status == WaitStatus::unsupported) {
      std::this_thread::sleep_for(10ms);
    }
    // Capture counters before signalling. Any write after this point makes
    // the next wait return immediately, even while the socket loop is busy.
    for (auto & w : watches) {w = observe(*w.counter);}
    signal();
  }
}

Rings::Rings(const Config & config, const Host & host)
: host_(host), buffer_(BufferOptions{host.space}), sources_(host.exports.size()),
  event_(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC)), watcher_(event_.get())
{
  if (event_.get() < 0) {throw std::system_error(errno, std::generic_category(), "eventfd");}
  if (!refresh()) {throw std::runtime_error("Waiting for local graph");}
  for (const auto & [name, peer] : config.hosts) {
    if (name == host.name) {continue;}
    for (const auto & edge : peer.exports) {
      try {
        imports_[name].push_back({edge.child, std::make_unique<DirectRingWriter>(
            host.space, edge.parent, edge.child)});
      } catch (const std::exception & e) {
        throw std::runtime_error("Cannot claim import " + edge.child + ": " + e.what());
      }
    }
  }
}

Rings::~Rings()
{
  // Report the final count even if the last burst ended inside the throttle window.
  for (const auto & [name, imports] : imports_) {
    for (const auto & input : imports) {
      if (input.rejected) {
        std::cerr << name << ": " << input.child << " rejected total "
                  << input.rejected << '\n';
      }
    }
  }
}

bool Rings::refresh()
{
  Buffer::GraphVersion current;
  if (buffer_.waitForGraphChange({}, current) != Status::ok) {return false;}
  if (version_.instance && version_.instance != current.instance) {return false;}
  if (version_.revision == current.revision && version_.instance) {return true;}

  std::vector<FrameInfo> frames;
  if (buffer_.frameTopology(frames) != Status::ok) {return false;}
  std::map<std::string, const FrameInfo *> by_name;
  for (const auto & frame : frames) {by_name.emplace(frame.name, &frame);}
  bool changed = false;
  for (size_t i = 0; i < sources_.size(); ++i) {
    const auto & edge = host_.exports[i];
    auto & src = sources_[i];
    auto it = by_name.find(edge.child);
    if (it == by_name.end() || !it->second->has_buffer) {continue;}
    const auto & frame = *it->second;
    if (frame.is_static || !by_name.count(edge.parent) ||
      by_name.at(edge.parent)->id != frame.parent)
    {
      // Preserve the wire index and mapping. The old watcher can still be
      // sleeping on this ring until we rebuild the watch list below.
      if (!src.disabled) {
        std::cerr << "Paused export " << edge.child << ": expected dynamic parent "
                  << edge.parent << '\n';
        src.disabled = true;
        changed = true;
      }
      continue;
    }
    if (src.disabled) {
      std::cerr << "Resumed export " << edge.child << '\n';
      src.disabled = false;
      changed = true;
    }
    if (src.ring) {continue;}
    src.parent = frame.parent;
    src.ring = std::make_unique<RingReader>(frame.shm_name, frame.shm_size, frame.id,
        frame.capacity, false);
    changed = true;
  }
  if (changed) {
    watcher_.stop();
    std::vector<Notification> counters;
    for (const auto & src : sources_) {
      if (src.ring && !src.disabled) {
        counters.push_back(observe(src.ring->view().header->notification));
      }
    }
    watcher_.start(std::move(counters));
    // Include samples committed before the watcher was armed.
    eventfd_write(event_.get(), 1);
  }
  version_ = current;
  return true;
}

void Rings::receive(const Host & peer, size_t index, const Sample & sample)
{
  auto & input = imports_.at(peer.name).at(index);
  const auto status = input.writer->insert(sample.timestamp, sample.pose);
  if (status == InsertStatus::accepted || status == InsertStatus::duplicate) {return;}
  // Reconnection may repeat the last sample. Never clear or rewrite local
  // history, even if a remote producer restarted with an older timestamp.
  if (status == InsertStatus::stale_handle || status == InsertStatus::listener_unavailable) {
    throw std::runtime_error("Local graph changed");
  }
  ++input.rejected;
  const auto now = std::chrono::steady_clock::now();
  if (now < input.next_warning) {return;}
  input.next_warning = now + 5s;
  const char * reason = "unexpected insert status";
  switch (status) {
    case InsertStatus::older: reason = "older timestamp"; break;
    case InsertStatus::conflict: reason = "conflicting timestamp"; break;
    case InsertStatus::busy: reason = "ring busy"; break;
    case InsertStatus::invalid: reason = "invalid pose"; break;
    case InsertStatus::exhausted: reason = "sequence exhausted"; break;
    default: break;
  }
  std::cerr << peer.name << ": rejected " << input.child
            << " at " << sample.timestamp << " ns (" << reason
            << ", total " << input.rejected << ")\n";
}
}  // namespace relay
