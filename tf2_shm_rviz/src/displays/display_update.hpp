// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

#include <chrono>
#include <type_traits>
#include <utility>

#include <rviz_common/display.hpp>

namespace tf2_shm_rviz::displays
{
// Resolve RViz's virtual update signature from its headers. Some releases have both overloads.
template<typename Display, typename = void>
struct DisplayUpdate
{
  using Delta = float;
};

template<typename Display>
struct DisplayUpdate<Display, std::void_t<decltype(std::declval<Display &>().update(
    std::chrono::nanoseconds{}, std::chrono::nanoseconds{}))>>
{
  using Delta = std::chrono::nanoseconds;
};

using DisplayDelta = DisplayUpdate<rviz_common::Display>::Delta;

inline double elapsedSeconds(float nanoseconds)
{
  return static_cast<double>(nanoseconds) * 1e-9;
}

inline double elapsedSeconds(std::chrono::nanoseconds elapsed)
{
  return std::chrono::duration<double>(elapsed).count();
}
}  // namespace tf2_shm_rviz::displays
