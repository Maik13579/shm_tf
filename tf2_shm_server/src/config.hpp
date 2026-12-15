// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <filesystem>

#include "tf2_shm_model/model.hpp"

namespace server
{
struct Config
{
  tf2_shm::WriterOptions options;
  tf2_shm::Model model;
};

Config load(const std::filesystem::path & path);
}  // namespace server
