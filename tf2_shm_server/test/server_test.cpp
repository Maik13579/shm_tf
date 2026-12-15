// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "tf2_shm_core/buffer.hpp"
#include "tf2_shm_core/direct_ring_writer.hpp"
#include "tf2_shm_core/transform_writer.hpp"
#include "tf2_shm_model/model.hpp"

namespace
{
using namespace tf2_shm;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

void check(bool condition, const std::string & message)
{
  if (!condition) {throw std::runtime_error(message);}
}

struct Fixture
{
  std::string name = "server_" + std::to_string(getpid()) + "_" + std::to_string(monotonic_now_ns());
  fs::path directory = name;
  fs::path config = directory / "robot.yaml";
  std::string common = "common: {domain_id: 7, shm_prefix: test, shm_namespace: " + name + "}\n";

  Fixture() {check(fs::create_directory(directory), "create fixture");}
  ~Fixture()
  {
    std::error_code ignored;
    fs::remove_all(directory, ignored);
  }

  void write(const std::string & body) const
  {
    std::ofstream out(config);
    out << common << body;
    check(out.good(), "write config");
  }
};

class Process
{
public:
  Process(const char * executable, const fs::path & config)
  {
    int output[2];
    check(pipe(output) == 0, "pipe");
    pid_ = fork();
    if (pid_ == 0) {
      close(output[0]);
      if (dup2(output[1], STDOUT_FILENO) < 0) {_exit(126);}
      close(output[1]);
      execl(executable, executable, "--config", config.c_str(), nullptr);
      _exit(127);
    }
    close(output[1]);
    fd_ = output[0];
    if (pid_ < 0) {
      close(fd_);
      throw std::runtime_error("fork");
    }
  }

  Process(const Process &) = delete;
  Process & operator=(const Process &) = delete;

  ~Process()
  {
    close(fd_);
    if (pid_ > 0) {
      kill(pid_, SIGKILL);
      waitpid(pid_, nullptr, 0);
    }
  }

  void ready()
  {
    // Read the startup line rather than guessing how long model loading takes.
    pollfd event{fd_, POLLIN, 0};
    check(poll(&event, 1, 4000) > 0, "startup timeout");
    char text[512];
    const auto n = read(fd_, text, sizeof(text));
    check(n >= 6 && std::string_view(text, 6) == "Ready ", "server failed to start");
  }

  void expect_exit(int code, int signal = 0)
  {
    if (signal) {check(kill(pid_, signal) == 0, "signal server");}
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    int status{};
    for (;;) {
      const auto waited = waitpid(pid_, &status, WNOHANG);
      if (waited == pid_) {break;}
      check(waited >= 0 || errno == EINTR, "waitpid failed");
      check(std::chrono::steady_clock::now() < deadline, "server did not exit");
      std::this_thread::sleep_for(5ms);
    }
    pid_ = -1;
    check(WIFEXITED(status) && WEXITSTATUS(status) == code, "unexpected server exit");
  }

private:
  pid_t pid_;
  int fd_;
};

void check_server(const char * binary)
{
  Fixture f;
  for (const auto * bad : {
      "buffer: {default_capcity: 8}", "buffer: {max_frames: 8, max_frames: 16}",
      "buffer: {max_frames: -1}", "buffer: {default_capacity: 3}", "buffer: {max_shm_bytes: 1}",
      "buffer: {direct_writers: {a: b, b: a}}",
      "buffer: {transform_writers: {camera: {child_prefixes: tag_}}}",
      "buffer: {direct_writers: {tag_1: base}, transform_writers: {cam: {child_prefixes: [tag_]}}}",
      "model: {files: [missing.yaml]}", "buffer: {}\n---\nbuffer: {}"})
  {
    f.write(bad);
    Process(binary, f.config).expect_exit(1);
  }

  const bool models = Model::supports("yaml");
  std::string settings = R"(buffer:
  max_frames: 32
  default_capacity: 8
  capacities: {base: 16}
  direct_writers: {base: odom}
  transform_writers:
    cam: {child_prefixes: [camera/, tag_], queue_capacity: 8, ring_capacity: 4, max_children: 3}
)";
  if (models) {
    std::ofstream(f.directory / "first.yml") <<
      "static_transforms: [{parent: base, child: mount, xyz: [1, 0, 0]}]\n";
    std::ofstream(f.directory / "last.yaml") <<
      "static_transforms: [{parent: base, child: mount, xyz: [2, 0, 0]}]\n";
    f.write("buffer: {direct_writers: {mount: base}}\nmodel: {files: [first.yml]}");
    Process(binary, f.config).expect_exit(1);
    settings += "model: {files: [first.yml, last.yaml]}\n";
  }
  f.write(settings);
  BufferOptions space;
  space.domain_id = 7;
  space.shm_prefix = "test";
  space.shm_namespace = f.name;
  Buffer reader(space);
  Process server(binary, f.config);
  server.ready();
  Process(binary, f.config).expect_exit(1);  // Cannot take over an active owner.
  std::this_thread::sleep_for(WriterOptions{}.liveness_lease + 200ms);
  DirectRingWriter direct(space, "odom", "base");
  TransformWriter camera(space, "cam");
  check(direct.insert(100, {}) == InsertStatus::accepted, "direct write after idle lease");
  check(camera.try_enqueue_static(models ? "mount" : "base", "camera/front", {}) ==
    EnqueueStatus::queued, "static submission");
  check(camera.try_enqueue("camera/front", "tag_42", 100, {}) == EnqueueStatus::queued,
    "detection submission");
  const auto result = reader.lookupTransform("odom", "tag_42", 100, 2s);
  check(result.status == Status::ok && result.pose.translation.x() == (models ? 2 : 0),
    "compose model, direct edge and queue");
  Buffer::FrameHistory h;
  check(reader.frameHistory("base", h) == Status::ok && h.frame.capacity == 16, "capacity override");
  check(reader.frameHistory("tag_42", h) == Status::ok && h.frame.capacity == 4, "queue capacity");
  server.expect_exit(0, SIGINT);
  check(camera.try_enqueue_static("base", "camera/front", {}) ==
    EnqueueStatus::listener_unavailable, "old owner must be offline");

  Process replacement(binary, f.config);
  replacement.ready();
  check(camera.try_enqueue_static("base", "camera/front", {}) ==
    EnqueueStatus::stale_handle, "old producer must be stale");
  check(!reader.getFrameId("tag_42"), "transient frames must be gone");
  if (models) {
    const auto mount = reader.lookupTransform("base", "mount", 500, 1s);
    check(mount.status == Status::ok && mount.pose.translation.x() == 2, "model reload");
  }
  // The reader can reconnect, but the new owner needs a fresh claim and runtime mount.
  TransformWriter camera_after_restart(space, "cam");
  check(camera_after_restart.try_enqueue_batch({
      {"base", "camera/front", 0, {}, true}, {"camera/front", "tag_42", 1, {}, false}}) ==
    EnqueueStatus::queued, "reclaim camera after restart");
  check(reader.lookupTransform("base", "tag_42", 1, 2s).status == Status::ok,
    "reuse reader after restart");
  check(!reader.lookupTransform("odom", "tag_42", 1), "old direct history must be gone");
  replacement.expect_exit(0, SIGTERM);
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    check(argc == 2, "expected server binary");
    check_server(argv[1]);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
