// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include "tf2_shm_core/registry.hpp"

namespace tf2_shm::detail
{
struct DirectGate
{
  static constexpr std::uint32_t writing = 1U;
  static constexpr std::uint32_t paused = 2U;

  FrameId child{}, parent{};
  std::atomic<std::uint32_t> state{0};

  void pause() noexcept;
  void resume() noexcept;
  void finish_append() noexcept;
  bool drain(const std::string & ring_name, Deadline deadline) noexcept;
};

class AppendGuard
{
public:
  explicit AppendGuard(DirectGate & gate) noexcept;
  ~AppendGuard();
  explicit operator bool() const noexcept {return gate_ != nullptr;}
  AppendGuard(const AppendGuard &) = delete;
  AppendGuard & operator=(const AppendGuard &) = delete;

private:
  DirectGate * gate_;
};

inline std::string direct_control_object(const std::string & instance)
{
  return instance + "_direct";
}

class DirectControls
{
public:
  static std::size_t size(std::size_t count) noexcept;
  static DirectControls create(const std::string & instance, std::uint32_t count);
  static DirectControls open(const std::string & instance, std::uint32_t max_frames);
  void publish() noexcept;
  DirectGate * entries() const noexcept {return entries_;}
  std::uint32_t count() const noexcept;

private:
  explicit DirectControls(SharedMemory mapping);
  struct Header;
  SharedMemory mapping_;
  Header * header_;
  DirectGate * entries_;
};
}  // namespace tf2_shm::detail
