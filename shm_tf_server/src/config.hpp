// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <filesystem>

#include "shm_tf_model/model.hpp"

namespace server
{
struct Config
{
  shm_tf::WriterOptions options;
  shm_tf::Model model;
};

Config load(const std::filesystem::path & path);
}  // namespace server
