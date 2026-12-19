/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 */

#include "shm_tf_c/shm_tf.h"
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { \
  fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); goto cleanup; \
} } while (0)

static int ready(shm_tf_request *request)
{
  struct pollfd fd = {shm_tf_request_fd(request), POLLIN, 0};
  return poll(&fd, 1, 2000) == 1 && (fd.revents & POLLIN);
}

static int exercise(int fallback)
{
  int result = 1;
  char name[64];
  snprintf(name, sizeof(name), "extended_%ld_%lld", (long)getpid(),
    (long long)shm_tf_monotonic_now_ns());
  shm_tf_writer *writer = NULL;
  shm_tf_buffer *buffer = NULL;
  shm_tf_cancellation *cancel = NULL;
  shm_tf_request *request = NULL;
  const shm_tf_capacity cap = {"odom", 8};
  const shm_tf_writer_config config = {
    .options = {.namespace_options = {.shm_namespace = name}, .max_frames = 16},
    .capacities = &cap, .capacity_count = 1, .preallocate_configured = 1
  };
  const shm_tf_buffer_options options = {
    .namespace_options = config.options.namespace_options, .disable_futex_waitv = fallback
  };
  CHECK(shm_tf_writer_open_configured(&config, &writer) == SHM_TF_OK);
  CHECK(shm_tf_buffer_open_with_options(&options, &buffer) == SHM_TF_OK);
  CHECK(shm_tf_discovery_name(buffer));
  shm_tf_graph_version version = {0};
  CHECK(!shm_tf_wait_for_graph_change(buffer, version, 0, NULL, &version));
  shm_tf_query q = {"map", "odom", 20, NULL, 0};
  shm_tf_pose pose;
  CHECK(!shm_tf_lookup_async(buffer, &q, 2000000000, &request));
  CHECK(shm_tf_request_result(request, &pose) == SHM_TF_PENDING);
  shm_tf_transform_update updates[] = {
    {"map", "odom", {10, {1, 0, 0}, {0, 0, 0, 1}}, 0},
    {"map", "odom", {30, {3, 0, 0}, {0, 0, 0, 1}}, 0}
  };
  shm_tf_insertion inserted[2];
  CHECK(!shm_tf_writer_insert_detailed(writer, updates, 2, inserted));
  CHECK(!inserted[0].status && !inserted[1].status && inserted[1].previous_ns == 10);
  CHECK(ready(request));
  CHECK(!shm_tf_request_result(request, &pose) && pose.translation[0] == 2);
  shm_tf_request_destroy(request);
  request = NULL;
  CHECK(!shm_tf_wait_for_graph_change(buffer, version, 0, NULL, &version));
  CHECK(!shm_tf_wait_for_transform_change(buffer, "map", "odom", NULL, 0, NULL, &pose));
  CHECK(pose.timestamp_ns == 30);
  CHECK(!shm_tf_can_transform(buffer, &q, 0));
  CHECK(shm_tf_can_transform(buffer, &q, -1) == SHM_TF_INVALID_ARGUMENT);
  shm_tf_query full_query = {"odom", "odom", 30, "map", 10};
  CHECK(!shm_tf_can_transform(buffer, &full_query, 0));
  full_query.target_time_ns = 5;
  CHECK(shm_tf_can_transform(buffer, &full_query, 0) == SHM_TF_PAST);
  shm_tf_matrix matrix;
  CHECK(!shm_tf_lookup_matrix(buffer, &q, 0, &matrix) && matrix.values[3] == 2);
  CHECK(!shm_tf_lookup_full(buffer, "odom", 10, "odom", 30, "map", 0, &pose));
  CHECK(pose.translation[0] == 2);
  shm_tf_path path = {0};
  CHECK(!shm_tf_get_frame_id(buffer, "odom", &path.source));
  CHECK(!shm_tf_get_parent(buffer, path.source, 0, &path.target));
  CHECK(!shm_tf_preload(buffer, path.source));
  CHECK(!shm_tf_prepare(buffer, path.target, path.source));
  CHECK(!shm_tf_lookup_handles(buffer, &path, 30, 0, &pose));
  const int64_t times[] = {30, 10, 40};
  double output[48];
  size_t count = 0;
  CHECK(shm_tf_lookup_batch(buffer, &path, times, 3, NULL, output, &count) == SHM_TF_FUTURE);
  CHECK(count == 2 && output[3] == 3 && output[19] == 1);
  path.fixed = path.target;
  path.target = path.source;
  path.target_time_ns = 10;
  const double points[] = {1, 0, 0, 2, 0, 0};
  CHECK(!shm_tf_lookup_batch(buffer, &path, times, 2, points, output, &count));
  CHECK(count == 2 && output[0] == 3 && output[3] == 2);
  shm_tf_frame_info frames[2] = {0};
  CHECK(shm_tf_frame_topology(buffer, frames, 1, &count) == SHM_TF_BUFFER_TOO_SMALL);
  CHECK(count == 2 && frames[0].id == 0);
  CHECK(!shm_tf_frame_topology(buffer, frames, 2, &count));
  shm_tf_frame_name chain[2];
  CHECK(!shm_tf_frame_chain(buffer, &q, chain, 2, &count) && count == 2);
  shm_tf_frame_history history;
  CHECK(!shm_tf_get_frame_history(buffer, "odom", &history));
  CHECK(history.frame.capacity == 8 && history.history.retained == 2);
  CHECK(!strcmp(history.parent_name, "map"));
  shm_tf_inspection inspection;
  CHECK(!shm_tf_inspect_lookup(buffer, "map", "odom", 35, &inspection));
  CHECK(inspection.status == SHM_TF_FUTURE && inspection.has_history);
  shm_tf_graph_info graph;
  CHECK(!shm_tf_writer_graph(writer, &graph, frames, 2, &count));
  CHECK(count == 2 && graph.abi == shm_tf_registry_abi_version());
  CHECK(!shm_tf_cancellation_create(&cancel));
  shm_tf_cancel(cancel);
  CHECK(shm_tf_cancelled(cancel) && shm_tf_cancellation_fd(cancel) >= 0);
  q.source_time_ns = 40;
  CHECK(shm_tf_lookup_query(buffer, &q, 1000000000, cancel, &pose) == SHM_TF_CANCELLED);
  q.fixed = "map";
  CHECK(!shm_tf_lookup_async(buffer, &q, 1000000, &request));
  CHECK(ready(request) && shm_tf_request_result(request, &pose) == SHM_TF_TIMEOUT);
  shm_tf_request_destroy(request);
  request = NULL;
  CHECK(!shm_tf_lookup_async(buffer, &q, 5000000000LL, &request));
  shm_tf_request_cancel(request);
  CHECK(ready(request) && shm_tf_request_result(request, &pose) == SHM_TF_CANCELLED);
  shm_tf_request_destroy(request);
  request = NULL;
  CHECK(!shm_tf_lookup_async(buffer, &q, 5000000000LL, &request));
  shm_tf_buffer_destroy(buffer);
  buffer = NULL;
  CHECK(ready(request) && shm_tf_request_result(request, &pose) == SHM_TF_STOPPED);
  result = 0;
cleanup:
  shm_tf_request_destroy(request);
  shm_tf_cancellation_destroy(cancel);
  shm_tf_buffer_destroy(buffer);
  shm_tf_writer_destroy(writer);
  return result;
}

int main(void)
{
  return exercise(0) || exercise(1);
}
