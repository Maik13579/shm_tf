/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 */

#include "tf2_shm_c/tf2_shm.h"
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { \
  fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); goto cleanup; \
} } while (0)

static int ready(tf2_shm_request *request)
{
  struct pollfd fd = {tf2_shm_request_fd(request), POLLIN, 0};
  return poll(&fd, 1, 2000) == 1 && (fd.revents & POLLIN);
}

static int exercise(int fallback)
{
  int result = 1;
  char name[64];
  snprintf(name, sizeof(name), "extended_%ld_%lld", (long)getpid(),
    (long long)tf2_shm_monotonic_now_ns());
  tf2_shm_writer *writer = NULL;
  tf2_shm_buffer *buffer = NULL;
  tf2_shm_cancellation *cancel = NULL;
  tf2_shm_request *request = NULL;
  const tf2_shm_capacity cap = {"odom", 8};
  const tf2_shm_writer_config config = {
    .options = {.namespace_options = {.shm_namespace = name}, .max_frames = 16},
    .capacities = &cap, .capacity_count = 1, .preallocate_configured = 1
  };
  const tf2_shm_buffer_options options = {
    .namespace_options = config.options.namespace_options, .disable_futex_waitv = fallback
  };
  CHECK(tf2_shm_writer_open_configured(&config, &writer) == TF2_SHM_OK);
  CHECK(tf2_shm_buffer_open_with_options(&options, &buffer) == TF2_SHM_OK);
  CHECK(tf2_shm_discovery_name(buffer));
  tf2_shm_graph_version version = {0};
  CHECK(!tf2_shm_wait_for_graph_change(buffer, version, 0, NULL, &version));
  tf2_shm_query q = {"map", "odom", 20, NULL, 0};
  tf2_shm_pose pose;
  CHECK(!tf2_shm_lookup_async(buffer, &q, 2000000000, &request));
  CHECK(tf2_shm_request_result(request, &pose) == TF2_SHM_PENDING);
  tf2_shm_transform_update updates[] = {
    {"map", "odom", {10, {1, 0, 0}, {0, 0, 0, 1}}, 0},
    {"map", "odom", {30, {3, 0, 0}, {0, 0, 0, 1}}, 0}
  };
  tf2_shm_insertion inserted[2];
  CHECK(!tf2_shm_writer_insert_detailed(writer, updates, 2, inserted));
  CHECK(!inserted[0].status && !inserted[1].status && inserted[1].previous_ns == 10);
  CHECK(ready(request));
  CHECK(!tf2_shm_request_result(request, &pose) && pose.translation[0] == 2);
  tf2_shm_request_destroy(request);
  request = NULL;
  CHECK(!tf2_shm_wait_for_graph_change(buffer, version, 0, NULL, &version));
  CHECK(!tf2_shm_wait_for_transform_change(buffer, "map", "odom", NULL, 0, NULL, &pose));
  CHECK(pose.timestamp_ns == 30);
  CHECK(!tf2_shm_can_transform(buffer, &q, 0));
  tf2_shm_matrix matrix;
  CHECK(!tf2_shm_lookup_matrix(buffer, &q, 0, &matrix) && matrix.values[3] == 2);
  CHECK(!tf2_shm_lookup_full(buffer, "odom", 10, "odom", 30, "map", 0, &pose));
  CHECK(pose.translation[0] == 2);
  tf2_shm_path path = {0};
  CHECK(!tf2_shm_get_frame_id(buffer, "odom", &path.source));
  CHECK(!tf2_shm_get_parent(buffer, path.source, 0, &path.target));
  CHECK(!tf2_shm_preload(buffer, path.source));
  CHECK(!tf2_shm_prepare(buffer, path.target, path.source));
  CHECK(!tf2_shm_lookup_handles(buffer, &path, 30, 0, &pose));
  const int64_t times[] = {30, 10, 40};
  double output[48];
  size_t count = 0;
  CHECK(tf2_shm_lookup_batch(buffer, &path, times, 3, NULL, output, &count) == TF2_SHM_FUTURE);
  CHECK(count == 2 && output[3] == 3 && output[19] == 1);
  path.fixed = path.target;
  path.target = path.source;
  path.target_time_ns = 10;
  const double points[] = {1, 0, 0, 2, 0, 0};
  CHECK(!tf2_shm_lookup_batch(buffer, &path, times, 2, points, output, &count));
  CHECK(count == 2 && output[0] == 3 && output[3] == 2);
  tf2_shm_frame_info frames[2] = {0};
  CHECK(tf2_shm_frame_topology(buffer, frames, 1, &count) == TF2_SHM_BUFFER_TOO_SMALL);
  CHECK(count == 2 && frames[0].id == 0);
  CHECK(!tf2_shm_frame_topology(buffer, frames, 2, &count));
  tf2_shm_frame_name chain[2];
  CHECK(!tf2_shm_frame_chain(buffer, &q, chain, 2, &count) && count == 2);
  tf2_shm_frame_history history;
  CHECK(!tf2_shm_get_frame_history(buffer, "odom", &history));
  CHECK(history.frame.capacity == 8 && history.history.retained == 2);
  CHECK(!strcmp(history.parent_name, "map"));
  tf2_shm_inspection inspection;
  CHECK(!tf2_shm_inspect_lookup(buffer, "map", "odom", 35, &inspection));
  CHECK(inspection.status == TF2_SHM_FUTURE && inspection.has_history);
  tf2_shm_graph_info graph;
  CHECK(!tf2_shm_writer_graph(writer, &graph, frames, 2, &count));
  CHECK(count == 2 && graph.abi == tf2_shm_registry_abi_version());
  CHECK(!tf2_shm_cancellation_create(&cancel));
  tf2_shm_cancel(cancel);
  CHECK(tf2_shm_cancelled(cancel) && tf2_shm_cancellation_fd(cancel) >= 0);
  q.source_time_ns = 40;
  CHECK(tf2_shm_lookup_query(buffer, &q, 1000000000, cancel, &pose) == TF2_SHM_CANCELLED);
  q.fixed = "map";
  CHECK(!tf2_shm_lookup_async(buffer, &q, 1000000, &request));
  CHECK(ready(request) && tf2_shm_request_result(request, &pose) == TF2_SHM_TIMEOUT);
  tf2_shm_request_destroy(request);
  request = NULL;
  CHECK(!tf2_shm_lookup_async(buffer, &q, 5000000000LL, &request));
  tf2_shm_request_cancel(request);
  CHECK(ready(request) && tf2_shm_request_result(request, &pose) == TF2_SHM_CANCELLED);
  tf2_shm_request_destroy(request);
  request = NULL;
  CHECK(!tf2_shm_lookup_async(buffer, &q, 5000000000LL, &request));
  tf2_shm_buffer_destroy(buffer);
  buffer = NULL;
  CHECK(ready(request) && tf2_shm_request_result(request, &pose) == TF2_SHM_STOPPED);
  result = 0;
cleanup:
  tf2_shm_request_destroy(request);
  tf2_shm_cancellation_destroy(cancel);
  tf2_shm_buffer_destroy(buffer);
  tf2_shm_writer_destroy(writer);
  return result;
}

int main(void)
{
  return exercise(0) || exercise(1);
}
