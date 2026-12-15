// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Describe TF2 shared-memory events recorded by LTTng.

#undef LTTNG_UST_TRACEPOINT_PROVIDER
#define LTTNG_UST_TRACEPOINT_PROVIDER tf2_shm
#undef LTTNG_UST_TRACEPOINT_INCLUDE
#define LTTNG_UST_TRACEPOINT_INCLUDE "tf2_shm_core/detail/tracepoints.hpp"

#if !defined(TF2_SHM_DETAIL_TRACEPOINTS_HPP) || defined(LTTNG_UST_TRACEPOINT_HEADER_MULTI_READ)
#define TF2_SHM_DETAIL_TRACEPOINTS_HPP

#include <cstdint>
#include <lttng/tracepoint.h>

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, tf_received,
  LTTNG_UST_TP_ARGS(std::int64_t, stamp_ns, const char *, parent, const char *, child, int, is_static),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::int64_t, stamp_ns, stamp_ns)
    lttng_ust_field_string(parent, parent)
    lttng_ust_field_string(child, child)
    lttng_ust_field_integer(int, is_static, is_static)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, tf_message_end,
  LTTNG_UST_TP_ARGS(std::uint64_t, transform_count),
  LTTNG_UST_TP_FIELDS(lttng_ust_field_integer(std::uint64_t, transform_count, transform_count))
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, sample_published,
  LTTNG_UST_TP_ARGS(std::int64_t, stamp_ns, const char *, child, const char *, instance,
    std::uint32_t, frame_id, int, topology_changed),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::int64_t, stamp_ns, stamp_ns)
    lttng_ust_field_string(child, child)
    lttng_ust_field_string(instance, instance)
    lttng_ust_field_integer(std::uint32_t, frame_id, frame_id)
    lttng_ust_field_integer(int, topology_changed, topology_changed)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, graph_committed,
  LTTNG_UST_TP_ARGS(const char *, instance, std::uint64_t, revision, std::uint32_t, frame_count),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_string(instance, instance)
    lttng_ust_field_integer(std::uint64_t, revision, revision)
    lttng_ust_field_integer(std::uint32_t, frame_count, frame_count)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, direct_sample_published,
  LTTNG_UST_TP_ARGS(std::int64_t, stamp_ns, const char *, child, const char *, instance,
    std::uint32_t, frame_id),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::int64_t, stamp_ns, stamp_ns)
    lttng_ust_field_string(child, child)
    lttng_ust_field_string(instance, instance)
    lttng_ust_field_integer(std::uint32_t, frame_id, frame_id)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_claim,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, const char *, name),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_string(name, name)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_submit,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, std::uint64_t, generation,
    std::uint64_t, first, std::uint64_t, count, std::uint64_t, depth),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_integer(std::uint64_t, generation, generation)
    lttng_ust_field_integer(std::uint64_t, first, first)
    lttng_ust_field_integer(std::uint64_t, count, count)
    lttng_ust_field_integer(std::uint64_t, depth, depth)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_refused,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, std::uint64_t, generation,
    std::uint64_t, count, std::uint64_t, depth, int, reason),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_integer(std::uint64_t, generation, generation)
    lttng_ust_field_integer(std::uint64_t, count, count)
    lttng_ust_field_integer(std::uint64_t, depth, depth)
    lttng_ust_field_integer(int, reason, reason)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_notify,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, std::uint64_t, first, int, woken),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_integer(std::uint64_t, first, first)
    lttng_ust_field_integer(int, woken, woken)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_wait_end,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, int, outcome),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(int, outcome, outcome)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_drain,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, std::uint64_t, first,
    std::uint64_t, count, std::uint64_t, depth),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_integer(std::uint64_t, first, first)
    lttng_ust_field_integer(std::uint64_t, count, count)
    lttng_ust_field_integer(std::uint64_t, depth, depth)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, queue_result,
  LTTNG_UST_TP_ARGS(
    std::uint64_t, instance, std::uint32_t, queue_id, std::uint64_t, generation,
    std::uint64_t, seq, std::int64_t, stamp_ns, int, status, int, topology_changed,
    const char *, child),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, instance, instance)
    lttng_ust_field_integer(std::uint32_t, queue_id, queue_id)
    lttng_ust_field_integer(std::uint64_t, generation, generation)
    lttng_ust_field_integer(std::uint64_t, seq, seq)
    lttng_ust_field_integer(std::int64_t, stamp_ns, stamp_ns)
    lttng_ust_field_integer(int, status, status)
    lttng_ust_field_integer(int, topology_changed, topology_changed)
    lttng_ust_field_string(child, child)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, lookup_wait_begin,
  LTTNG_UST_TP_ARGS(int, reason, unsigned, notifications),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(int, reason, reason)
    lttng_ust_field_integer(unsigned, notifications, notifications)
  )
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, lookup_wait_end,
  LTTNG_UST_TP_ARGS(int, outcome),
  LTTNG_UST_TP_FIELDS(lttng_ust_field_integer(int, outcome, outcome))
)

LTTNG_UST_TRACEPOINT_EVENT(tf2_shm, async_request,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id, std::int64_t, stamp_ns,
    const char *, target, const char *, source),
  LTTNG_UST_TP_FIELDS(
    lttng_ust_field_integer(std::uint64_t, request_id, request_id)
    lttng_ust_field_integer(std::int64_t, stamp_ns, stamp_ns)
    lttng_ust_field_string(target, target)
    lttng_ust_field_string(source, source)
  )
)

LTTNG_UST_TRACEPOINT_EVENT_CLASS(tf2_shm, async_request_marker,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id),
  LTTNG_UST_TP_FIELDS(lttng_ust_field_integer(std::uint64_t, request_id, request_id))
)

LTTNG_UST_TRACEPOINT_EVENT_INSTANCE(tf2_shm, async_request_marker, tf2_shm, async_ready,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id))
LTTNG_UST_TRACEPOINT_EVENT_INSTANCE(tf2_shm, async_request_marker, tf2_shm, async_callback_begin,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id))
LTTNG_UST_TRACEPOINT_EVENT_INSTANCE(tf2_shm, async_request_marker, tf2_shm, async_callback_end,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id))
LTTNG_UST_TRACEPOINT_EVENT_INSTANCE(tf2_shm, async_request_marker, tf2_shm, async_cancelled,
  LTTNG_UST_TP_ARGS(std::uint64_t, request_id))

#endif

#include <lttng/tracepoint-event.h>
