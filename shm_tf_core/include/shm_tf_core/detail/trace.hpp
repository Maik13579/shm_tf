// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

#pragma once

/// Internal instrumentation. Disabled builds discard the call and its arguments.
#ifdef SHM_TF_ENABLE_TRACING
#include "shm_tf_core/detail/tracepoints.hpp"
#define SHM_TF_TRACE(event, ...) lttng_ust_tracepoint(shm_tf, event, __VA_ARGS__)
#else
#define SHM_TF_TRACE(...) ((void)0)
#endif
