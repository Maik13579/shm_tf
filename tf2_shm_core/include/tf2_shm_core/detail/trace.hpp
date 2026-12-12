// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

/// Internal instrumentation. Disabled builds discard the call and its arguments.
#ifdef TF2_SHM_ENABLE_TRACING
#include "tf2_shm_core/detail/tracepoints.hpp"
#define TF2_SHM_TRACE(event, ...) lttng_ust_tracepoint(tf2_shm, event, __VA_ARGS__)
#else
#define TF2_SHM_TRACE(...) ((void)0)
#endif
