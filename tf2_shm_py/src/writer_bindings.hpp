// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Declare the Python bindings for the native graph writer.

#pragma once

#include <pybind11/pybind11.h>

void bind_writer(pybind11::module_ & module);
