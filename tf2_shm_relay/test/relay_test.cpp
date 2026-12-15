// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Exercise independent relay processes over loopback using real shared rings.

#include "../src/wire.hpp"

#include <tf2_shm_core/buffer.hpp>
#include <tf2_shm_core/transform_writer.hpp>
#include <tf2_shm_core/direct_ring_writer.hpp>

#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using namespace tf2_shm;
namespace
{
void check(bool value, const std::string & message)
{
  if (!value) {throw std::runtime_error(message);}
}

struct Process
{
  pid_t pid{-1};
  std::string log;

  std::string output() const
  {
    std::ifstream stream(log);
    return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
  }

  void wait_for(const std::string & message) const
  {
    for (int i = 0; i < 500; ++i) {
      if (output().find(message) != std::string::npos) {return;}
      std::this_thread::sleep_for(10ms);
    }
    throw std::runtime_error("Missing " + message + " in " + output());
  }

  void start(const char * executable, const std::string & file, const char * host)
  {
    log = file + "." + host + ".log";
    pid = fork();
    check(pid >= 0, "fork");
    if (pid == 0) {
      if (!std::freopen(log.c_str(), "w", stderr)) {_exit(127);}
      execl(executable, executable, "--config", file.c_str(), "--host", host, nullptr);
      _exit(127);
    }
  }

  int join()
  {
    int status{};
    for (int i = 0; i < 200; ++i) {
      if (waitpid(pid, &status, WNOHANG) == pid) {
        pid = -1;
        return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
      }
      std::this_thread::sleep_for(10ms);
    }
    throw std::runtime_error("Relay did not exit");
  }

  void stop()
  {
    check(kill(pid, SIGINT) == 0 && join() == 0, "Relay shutdown failed");
  }

  ~Process()
  {
    if (pid > 0) {
      kill(pid, SIGKILL);
      waitpid(pid, nullptr, 0);
    }
    std::remove(log.c_str());
  }
};

struct ConfigFile
{
  std::string name;
  ~ConfigFile() {std::remove(name.c_str());}
};

WriterOptions options(const std::string & name)
{
  WriterOptions opts;
  opts.shm_namespace = name;
  opts.liveness_lease = 60s;
  opts.max_frames = 16;
  opts.default_capacity = 512;
  opts.direct_writers = {{"odom", "map"}, {"base", "odom"}, {"tool", "base"}};
  return opts;
}

Pose pose(int stamp)
{
  return {Eigen::Quaterniond(0.5, 0.5, -0.5, 0.5), Eigen::Vector3d(stamp, 2.25, -3)};
}

void publish(DirectRingWriter & writer, int stamp)
{
  check(writer.insert(stamp, pose(stamp)) == InsertStatus::accepted, "Local write failed");
}

void expect(Buffer & reader, const std::string & child, int stamp, uint64_t count)
{
  const auto parent = child == "odom" ? "map" : (child == "base" ? "odom" : "base");
  const auto start = std::chrono::steady_clock::now();
  auto result = reader.lookupTransform(parent, child, stamp);
  while (!result && std::chrono::steady_clock::now() - start < 5s) {
    std::this_thread::sleep_for(2ms);
    result = reader.lookupTransform(parent, child, stamp);
  }
  check(result && result.timestamp == stamp &&
    result.pose.translation.isApprox(pose(stamp).translation) &&
    result.pose.rotation.isApprox(pose(stamp).rotation),
    "Wrong or missing " + child + " at " + std::to_string(stamp) + ": " + describe(result.status));
  Buffer::FrameHistory info;
  const auto status = reader.frameHistory(child, info);
  check(status == Status::ok && info.history.retained == count,
    child + " expected " + std::to_string(count) + " samples, got " +
    std::to_string(info.history.retained));
}

void wire_records()
{
  using namespace relay::wire;
  relay::Host host;
  host.name = "a";
  host.exports.push_back({"map", "odom"});
  check(hello(host) == std::string("TFR1\1a\1\3map\4odom", 16), "Changed fixed-only greeting");
  host.prefixes = {"tag_"};
  check(hello(host).substr(0, 4) == "TFR2", "Missing dynamic protocol version");
  std::string data;
  Sample sample;
  sample.timestamp = -123;
  const std::string parent(255, 'p'), child(255, 'c');
  append_dynamic(data, sample, parent, child);
  Names result;
  for (size_t i = 0; i < data.size(); ++i) {
    check(names(std::string_view(data).substr(0, i), result) == Parse::incomplete,
      "Fragment misread as a full record");
  }
  check(names(data, result) == Parse::complete && result.parent == parent &&
    result.child == child && decode(data.data()).timestamp == -123, "Bad name or timestamp");
  data[sample_size] = 0;
  check(names(data, result) == Parse::invalid, "Accepted empty name");
}

void expect_dynamic(Buffer & reader, const std::string & parent, const std::string & child,
  int stamp, uint64_t retained)
{
  const auto result = reader.lookupTransform(parent, child, stamp, 5s);
  check(result && result.timestamp == stamp && result.pose.translation.isApprox(pose(stamp).translation),
    "Wrong dynamic sample " + parent + " -> " + child + " at " + std::to_string(stamp));
  Buffer::FrameHistory h;
  check(reader.frameHistory(child, h) == Status::ok && h.history.retained == retained,
    "Unexpected history for " + child + ": " + std::to_string(h.history.retained));
}

void dynamic_hosts(const char * executable)
{
  const auto id = "mesh_" + std::to_string(getpid()) + "_" + std::to_string(monotonic_now_ns());
  ConfigFile file{id + ".yaml"};
  Process a, b, c, d;
  for (const auto & conflict : {
      "transform_writers: {lidar: {child_prefixes: [tag_1]}}",
      "frames: {tag_42: base}", "transform_writers: {relay: {child_prefixes: [obj_]}}"})
  {
    std::ofstream(file.name) << "hosts:\n"
      "  a: {address: 127.0.0.1, transform_writers: {cam: {child_prefixes: [tag_]}}}\n"
      "  b: {address: 127.0.0.2, " << conflict << "}\n";
    a.start(executable, file.name, "a");
    check(a.join() == 1, "Conflicting dynamic ownership accepted");
  }
  std::ofstream(file.name) << "port: " << 20000 + getpid() % 20000 << "\nhosts:\n"
    "  a: {address: 127.0.0.1, shm_namespace: " << id << "a, frames: {base: odom}, "
    "transform_writers: {cam: {child_prefixes: [tag_]}}}\n"
    "  b: {address: 127.0.0.2, shm_namespace: " << id << "b, "
    "transform_writers: {lidar: {child_prefixes: [obj_]}}}\n"
    "  c: {address: 127.0.0.3, shm_namespace: " << id << "c}\n"
    "  d: {address: 127.0.0.4, shm_namespace: " << id << "d}\n";

  auto first = options(id + "a"), second = options(id + "b"), third = options(id + "c");
  auto fourth = options(id + "d");
  first.transform_writers = {{"cam", {{"tag_"}}}, {"relay", {{"obj_"}}}};
  second.transform_writers = {{"lidar", {{"obj_"}}}, {"relay", {{"tag_"}}}};
  third.transform_writers = fourth.transform_writers = {{"relay", {{"tag_", "obj_"}}}};
  for (auto * host : {&first, &second, &third, &fourth}) {
    host->max_frames = 256;
    host->default_capacity = 8;
    if (host != &first) {host->transform_writers.at("relay").queue_capacity = 512;}
  }
  GraphWriter owner_a(first), owner_b(second), owner_d(fourth);
  check(owner_a.insert("front", "private", 1, pose(1)).status == InsertStatus::accepted,
    "Private frame insertion failed");
  auto owner_c = std::make_unique<GraphWriter>(third);
  Buffer ra(BufferOptions{first}), rb(BufferOptions{second}), rc(BufferOptions{third}),
    rd(BufferOptions{fourth});
  DirectRingWriter base(first, "odom", "base");
  TransformWriter cam(first, "cam"), lidar(second, "lidar");
  a.start(executable, file.name, "a");
  b.start(executable, file.name, "b");
  c.start(executable, file.name, "c");
  a.wait_for("b connected");
  a.wait_for("c connected");
  b.wait_for("c connected");
  check(cam.try_enqueue_batch({
      {"front", "tag_42", 1, pose(1)}, {"rear", "tag_42", 2, pose(2)},
      {"side", "tag_42", 3, pose(3)}, {"front", "tag_7", 1, pose(1)}}) ==
    EnqueueStatus::queued, "Could not enqueue detections");
  for (auto reader : {&rb, &rc}) {
    expect_dynamic(*reader, "side", "tag_42", 3, 3);
    expect_dynamic(*reader, "rear", "tag_42", 2, 3);
    expect_dynamic(*reader, "front", "tag_42", 1, 3);
    expect_dynamic(*reader, "front", "tag_7", 1, 1);
  }
  check(lidar.try_enqueue("lidar", "obj_1", 1, pose(1)) == EnqueueStatus::queued, "lidar");
  expect_dynamic(ra, "lidar", "obj_1", 1, 1);
  expect_dynamic(rc, "lidar", "obj_1", 1, 1);
  d.start(executable, file.name, "d");
  expect_dynamic(rd, "side", "tag_42", 3, 1);
  expect_dynamic(rd, "lidar", "obj_1", 1, 1);
  // Model an in-progress graph commit across a maintenance tick. Leave the
  // owner idle while its revision is odd. The relay must keep its TCP cursors.
  {
    auto mapping = SharedMemory::open_writer("/" + owner_b.graph().instance_id + "_registry",
        registry_size(second.max_frames));
    auto & revision = static_cast<RegistryHeader *>(mapping.writable())->revision;
    const auto stable = revision.load();
    check(!(stable & 1), "Expected an idle owner");
    revision.store(stable + 1);
    std::this_thread::sleep_for(550ms);
    revision.store(stable);
    check(b.output().find("retrying") == std::string::npos, "Busy owner treated as offline");
  }
  check(kill(b.pid, SIGSTOP) == 0, "Pause b");
  check(cam.try_enqueue("side", "tag_42", 4, pose(4)) == EnqueueStatus::queued, "four");
  expect_dynamic(rc, "side", "tag_42", 4, 4);
  publish(base, 4);
  expect(rd, "base", 4, 1);
  check(kill(b.pid, SIGCONT) == 0, "Resume b");
  expect_dynamic(rb, "side", "tag_42", 4, 4);
  b.stop();
  a.wait_for("b disconnected");
  check(cam.try_enqueue_batch({{"rear", "tag_42", 5, pose(5)},
      {"front", "tag_42", 6, pose(6)}}) == EnqueueStatus::queued, "offline updates");
  expect_dynamic(rc, "front", "tag_42", 6, 6);
  b.start(executable, file.name, "b");
  expect_dynamic(rb, "front", "tag_42", 6, 5);
  expect_dynamic(rb, "side", "tag_42", 4, 5);
  owner_c.reset();
  owner_c = std::make_unique<GraphWriter>(third);
  expect_dynamic(rc, "front", "tag_42", 6, 1);
  expect_dynamic(rc, "lidar", "obj_1", 1, 1);
  // More children than a single futex vector can hold, with no new relay
  // threads or wire IDs required. Each producer batch fits its own queue.
  for (int batch = 0; batch < 2; ++batch) {
    std::vector<TransformUpdate> tags;
    for (int i = 0; i < 80; ++i) {
      tags.push_back({"front", "tag_" + std::to_string(100 + batch * 80 + i), 7, pose(7)});
    }
    check(cam.try_enqueue_batch(tags) == EnqueueStatus::queued, "Tag burst refused");
    expect_dynamic(rd, "front", tags.back().child, 7, 1);
  }
  for (int i = 100; i < 260; ++i) {
    expect_dynamic(rc, "front", "tag_" + std::to_string(i), 7, 1);
  }
  check(!rd.getFrameId("private"), "Received an unconfigured child");
  d.stop();
  c.stop();
  b.stop();
  a.stop();
}

void exercise(const char * executable)
{
  const auto id = "relay_" + std::to_string(getpid()) + "_" + std::to_string(monotonic_now_ns());
  ConfigFile file{id + ".yaml"};
  Process a, b, c;
  const auto port = 20000 + getpid() % 20000;
  std::ofstream(file.name) << "hosts:\n"
    "  a: {address: 127.0.0.1, frames: {base: odom}}\n"
    "  b: {address: 127.0.0.2, frames: {base: odom}}\n";
  a.start(executable, file.name, "a");
  check(a.join() == 1, "Duplicate owners should be rejected");

  std::ofstream(file.name) << "port: " << port << "\nhosts:\n"
    "  a: {address: 127.0.0.1, shm_namespace: " << id << "a, frames: {base: odom, tool: base}}\n"
    "  b: {address: 127.0.0.2, shm_namespace: " << id << "b, frames: {odom: map}}\n"
    "  c: {address: 127.0.0.3, shm_namespace: " << id << "c, frames: {}}\n"
    "  d: {address: 127.0.0.4, shm_namespace: " << id << "d, frames: {}}\n";
  auto first = options(id + "a"), second = options(id + "b"), third = options(id + "c");
  // One ordinary GraphWriter edge is created after both peers connect.
  first.direct_writers.erase("tool");
  GraphWriter owner_a(first), owner_b(second);
  DirectRingWriter base(first, "odom", "base"), odom(second, "map", "odom");
  Buffer read_a(BufferOptions{first}), read_b(BufferOptions{second}), read_c(BufferOptions{third});
  publish(base, 1);
  publish(base, 2);
  publish(odom, 2);
  a.start(executable, file.name, "a");
  b.start(executable, file.name, "b");
  expect(read_b, "base", 2, 1);
  expect(read_a, "odom", 2, 1);
  check(owner_a.insert("base", "tool", 2, pose(2)).status == InsertStatus::accepted, "tool");
  expect(read_b, "tool", 2, 1);
  for (int i = 3; i <= 202; ++i) {publish(base, i);}
  expect(read_b, "base", 202, 201);

  // The third relay can start before its owner. The fourth never starts.
  c.start(executable, file.name, "c");
  auto owner_c = std::make_unique<GraphWriter>(third);
  expect(read_c, "base", 202, 1);
  expect(read_c, "odom", 2, 1);
  expect(read_c, "tool", 2, 1);
  // One unresponsive peer must not hold up the other connection.
  check(kill(b.pid, SIGSTOP) == 0, "Pause b");
  publish(base, 203);
  expect(read_c, "base", 203, 2);
  check(kill(b.pid, SIGCONT) == 0, "Resume b");
  expect(read_b, "base", 203, 202);
  b.stop();
  publish(base, 204);
  publish(base, 205);
  expect(read_c, "base", 205, 4);
  expect(read_b, "base", 203, 202);
  b.start(executable, file.name, "b");
  expect(read_b, "base", 205, 203);  // Keep the 202 existing samples, skip 204.
  expect(read_b, "base", 2, 203);
  publish(base, 206);
  expect(read_b, "base", 206, 204);
  publish(odom, 205);
  expect(read_c, "odom", 205, 2);
  expect(read_a, "odom", 205, 2);
  owner_c.reset();
  owner_c = std::make_unique<GraphWriter>(third);
  expect(read_c, "base", 206, 1);
  expect(read_c, "odom", 205, 1);
  // A local producer changes parent. Keep the other exports and imports
  // flowing through the same connections until the producer recovers.
  check(owner_a.insert("arm", "tool", 3, pose(3)).status == InsertStatus::accepted, "reparent");
  a.wait_for("Paused export tool");
  publish(base, 207);
  expect(read_b, "base", 207, 205);
  expect(read_c, "base", 207, 2);
  publish(odom, 206);
  expect(read_a, "odom", 206, 3);
  check(!read_b.lookupTransform("base", "tool", 3), "Forwarded wrong parent");
  check(owner_a.insert("base", "tool", 4, pose(4)).status == InsertStatus::accepted, "recover");
  expect(read_b, "tool", 4, 2);
  a.wait_for("Resumed export tool");
  check(b.output().find("a disconnected") == std::string::npos, "Dropped healthy session");

  // A clock rewind on just one machine leaves older imports rejected.
  // A later valid sample proves both rejected samples have been processed.
  owner_a.reset();
  publish(base, 1);
  publish(base, 2);
  publish(base, 208);
  expect(read_b, "base", 208, 206);
  b.wait_for("rejected base at 1 ns (older timestamp, total 1)");
  check(b.output().find("rejected base at 2 ns") == std::string::npos, "Unthrottled warning");
  c.stop();
  b.stop();
  check(b.output().find("base rejected total 2") != std::string::npos, "Wrong rejection total");
  a.stop();
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    check(argc == 2, "Expected relay executable path");
    wire_records();
    exercise(argv[1]);
    dynamic_hosts(argv[1]);
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
