// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "rings.hpp"
#include "wire.hpp"

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <iostream>
#include <system_error>

using namespace std::chrono_literals;

namespace relay
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr size_t max_queue = 256 * 1024;
constexpr int flags = SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC;

sockaddr_in endpoint(const Host & host, uint16_t port)
{
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = host.address;
  address.sin_port = htons(port);
  return address;
}

void listen_on(Fd & server, const Host & host, uint16_t port)
{
  server.reset(socket(AF_INET, flags, 0));
  const int on = 1;
  const auto addr = endpoint(host, port);
  if (server.get() < 0 ||
    setsockopt(server.get(), SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) < 0 ||
    bind(server.get(), reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) < 0 ||
    listen(server.get(), SOMAXCONN) < 0)
  {
    throw std::system_error(errno, std::generic_category(), "listen on " + host.name);
  }
}

struct Peer
{
  const Host & remote;
  const std::string expected;
  const std::string greeting;
  Fd socket_fd;
  bool connecting{}, ready{}, refill{};
  Clock::time_point retry{}, received{}, sent{};
  std::string input, output;
  std::vector<uint64_t> next;

  Peer(const Host & local, const Host & host)
  : remote(host), expected(wire::hello(host)), greeting(wire::hello(local)),
    next(local.exports.size()) {}

  void disconnect()
  {
    if (ready) {std::cerr << remote.name << " disconnected\n";}
    socket_fd.reset();
    connecting = ready = refill = false;
    input.clear();
    output.clear();
    retry = Clock::now() + 1s;
  }

  void attach(int fd, bool dialling)
  {
    socket_fd.reset(fd);
    connecting = dialling;
    const int on = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    sent = received = Clock::now();
    output = greeting;
  }

  void dial(const Host & local, uint16_t port)
  {
    const auto source = endpoint(local, 0);
    const auto target = endpoint(remote, port);
    const int fd = socket(AF_INET, flags, 0);
    if (fd < 0) {disconnect(); return;}
    attach(fd, true);
    // Use the advertised interface even on hosts with several addresses.
    if (bind(fd, reinterpret_cast<const sockaddr *>(&source), sizeof(source)) < 0 ||
      (connect(fd, reinterpret_cast<const sockaddr *>(&target), sizeof(target)) < 0 &&
      errno != EINPROGRESS))
    {
      disconnect();
    }
  }

  bool collect(const Rings & rings)
  {
    // A newly discovered child on an existing connection may already have
    // several samples. Only a fresh session starts from the latest one.
    next.resize(rings.sources().size(), 1);
    refill = false;
    for (size_t i = 0; i < next.size(); ++i) {
      const auto & src = rings.sources()[i];
      auto & seq = next[i];
      if (src.disabled) {seq = 0; continue;}  // Resume from the latest matching sample.
      if (!src.ring) {seq = 1; continue;}
      const auto & view = src.ring->view();
      const auto latest = view.header->latest.load(std::memory_order_acquire);
      // Zero is a new session. Never replay a disconnected peer's backlog.
      // Later wakes can coalesce, so drain every retained sequence in order.
      if (!seq) {seq = std::max<uint64_t>(1, latest);}
      const auto first = view.oldest(latest);
      if (seq < first) {
        std::cerr << remote.name << ": export ring overrun, lost " << first - seq << " samples\n";
        seq = first;
      }
      while (seq <= latest) {
        tf2_shm::Sample sample;
        if (!view.read(seq, sample)) {break;}
        if (!src.child.empty()) {
          // A new parent may have appeared since the topology snapshot.
          // Its commit wakes us again. Never advance past an unresolved ID.
          const auto * parent = rings.parent(sample.parent);
          if (!parent) {break;}
          if (output.size() + wire::dynamic_header + parent->size() + src.child.size() > max_queue) {
            refill = true;
            return true;
          }
          wire::append_dynamic(output, sample, *parent, src.child);
        } else if (sample.parent == src.parent) {
          if (output.size() + wire::sample_size > max_queue) {return false;}
          wire::append(output, i, sample);
        }
        ++seq;
      }
    }
    return true;
  }

  bool read_some(Rings & rings)
  {
    char chunk[16384];
    const auto n = recv(socket_fd.get(), chunk, sizeof(chunk), 0);
    if (n < 0) {return errno == EAGAIN || errno == EINTR;}
    if (!n) {return false;}
    received = Clock::now();
    input.append(chunk, n);
    if (!ready) {
      if (input.size() < expected.size()) {return true;}
      if (input.compare(0, expected.size(), expected) != 0) {
        std::cerr << remote.name << ": incompatible relay configuration\n";
        return false;
      }
      input.erase(0, expected.size());
      // A ring can appear between maintenance ticks. Prime the cursor from
      // its latest sample before processing any subsequent notifications.
      if (!rings.refresh()) {throw std::runtime_error("Local graph changed");}
      ready = true;
      std::cerr << remote.name << " connected\n";
      next.assign(rings.sources().size(), 0);
      if (!collect(rings)) {return false;}
    }
    size_t pos = 0;
    while (pos < input.size()) {
      const auto id = static_cast<unsigned char>(input[pos]);
      if (!id) {++pos; continue;}
      if (id == wire::dynamic_id) {
        if (remote.prefixes.empty()) {return false;}
        wire::Names names;
        const auto record = std::string_view(input).substr(pos);
        const auto status = wire::names(record, names);
        if (status == wire::Parse::incomplete) {break;}
        if (status == wire::Parse::invalid ||
          !rings.receive(remote, names.parent, names.child, wire::decode(record.data())))
        {
          return false;
        }
        pos += wire::dynamic_header + names.parent.size() + names.child.size();
        continue;
      }
      if (id > remote.exports.size()) {return false;}
      if (input.size() - pos < wire::sample_size) {break;}
      rings.receive(remote, id - 1, wire::decode(input.data() + pos));
      pos += wire::sample_size;
    }
    input.erase(0, pos);
    return true;
  }

  bool process(short events, Rings & rings, bool updates)
  {
    if (events & (POLLERR | POLLHUP | POLLNVAL)) {return false;}
    if (connecting) {
      if (!(events & POLLOUT)) {return true;}
      int error = 0;
      socklen_t len = sizeof(error);
      if (getsockopt(socket_fd.get(), SOL_SOCKET, SO_ERROR, &error, &len) || error) {return false;}
      connecting = false;
    }
    if ((events & POLLIN) && !read_some(rings)) {return false;}
    if (updates && ready && !refill && !collect(rings)) {
      std::cerr << remote.name << ": send queue full\n";
      return false;
    }
    if (!output.empty()) {
      const auto n = send(socket_fd.get(), output.data(), output.size(), MSG_NOSIGNAL);
      if (n < 0) {return errno == EAGAIN || errno == EINTR;}
      output.erase(0, n);
      sent = Clock::now();
      if (refill && output.empty() && !collect(rings)) {return false;}
    }
    return true;
  }
};

void session(const Config & config, const Host & local, int signals, int server, Rings & rings)
{
  // Exactly one bidirectional connection per pair. Lexicographically smaller
  // host names dial. No connection or send can block another peer.
  std::map<uint32_t, Peer> peers;
  for (const auto & [name, host] : config.hosts) {
    if (name != local.name) {peers.try_emplace(host.address, local, host);}
  }
  std::vector<pollfd> fds;
  auto tick = Clock::now();
  for (;;) {
    const auto now = Clock::now();
    if (now >= tick) {
      if (!rings.refresh()) {throw std::runtime_error("Local graph offline or replaced");}
      tick = now + 250ms;
      for (auto & [address, peer] : peers) {
        if (peer.socket_fd.get() < 0) {
          if (local.name < peer.remote.name && now >= peer.retry) {peer.dial(local, config.port);}
        } else if (now - peer.received >= 3s) {
          peer.disconnect();
        } else if (peer.ready && peer.output.empty() && now - peer.sent >= 1s) {
          peer.output.push_back(0);
        }
      }
    }
    fds.clear();
    fds.push_back({signals, POLLIN, 0});
    fds.push_back({rings.event(), POLLIN, 0});
    fds.push_back({server, POLLIN, 0});
    for (auto & [address, peer] : peers) {
      short events = POLLIN;
      if (!peer.output.empty()) {events |= POLLOUT;}
      fds.push_back({peer.socket_fd.get(), events, 0});
    }
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(tick - Clock::now());
    if (poll(fds.data(), fds.size(), std::max<int>(0, timeout.count())) < 0) {
      if (errno == EINTR) {continue;}
      throw std::system_error(errno, std::generic_category(), "poll");
    }
    if (fds[0].revents) {return;}
    const bool updates = fds[1].revents & POLLIN;
    eventfd_t count;
    if (updates) {
      eventfd_read(rings.event(), &count);
      if (!local.prefixes.empty() && !rings.refresh()) {
        throw std::runtime_error("Local graph changed");
      }
    }
    size_t i = 3;
    for (auto & [address, peer] : peers) {
      const auto & fd = fds[i++];
      if (fd.fd >= 0 && !peer.process(fd.revents, rings, updates)) {peer.disconnect();}
    }
    if (fds[2].revents & POLLIN) {
      sockaddr_in remote{};
      socklen_t len = sizeof(remote);
      const int fd = accept4(server, reinterpret_cast<sockaddr *>(&remote), &len,
          SOCK_NONBLOCK | SOCK_CLOEXEC);
      if (fd < 0) {continue;}
      const auto it = peers.find(remote.sin_addr.s_addr);
      if (it != peers.end() && it->second.remote.name < local.name &&
        it->second.socket_fd.get() < 0)
      {
        it->second.attach(fd, false);
      } else {
        close(fd);
      }
    }
  }
}
}  // namespace

void run(const Config & config, const Host & local, int signals)
{
  std::string last_error;
  for (;;) {
    try {
      Rings rings(config, local);
      Fd server;
      listen_on(server, local, config.port);
      last_error.clear();
      session(config, local, signals, server.get(), rings);
      return;
    } catch (const std::exception & e) {
      if (last_error != e.what()) {
        last_error = e.what();
        std::cerr << last_error << ", retrying\n";
      }
      pollfd stop{signals, POLLIN, 0};
      if (poll(&stop, 1, 500) > 0) {return;}
    }
  }
}
}  // namespace relay
