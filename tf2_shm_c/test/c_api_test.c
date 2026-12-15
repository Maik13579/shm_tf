/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Check statuses, pose conversion, interpolation, and writer lifecycle from C.
 */

#include "tf2_shm_c/tf2_shm.h"
#ifdef TF2_SHM_WITH_MODEL
#include "tf2_shm_c/model.h"
#endif

#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
      goto cleanup; \
    } \
  } while (0)

static int near(double actual, double expected)
{
  return actual > expected - 1e-8 && actual < expected + 1e-8;
}

int main(void)
{
  char namespace_name[48];
  struct timespec now;
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {return 1;}
  snprintf(namespace_name, sizeof(namespace_name), "c_api_%ld_%ld_%ld",
    (long)getpid(), (long)now.tv_sec, now.tv_nsec);
  const tf2_shm_namespace_options namespace_options = {
    .shm_namespace = namespace_name, .use_domain_id = 1
  };
  tf2_shm_writer_options writer_options = {
    .namespace_options = namespace_options, .max_frames = 4, .default_capacity = 8
  };
  tf2_shm_buffer *buffer = NULL;
  tf2_shm_writer *writer = NULL;
  tf2_shm_writer *other_writer = NULL;
  tf2_shm_transform_writer *camera = NULL;
  tf2_shm_ring_writer *direct = NULL;
  tf2_shm_ring_writer *other_direct = NULL;
  const tf2_shm_pose mount = {1, {5.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
  tf2_shm_pose sample = {10, {1.0, 2.0, 3.0}, {0.0, 0.0, 0.6, 0.8}};
  tf2_shm_pose result = {.timestamp_ns = -1};
  int exit_code = 1;
#ifdef TF2_SHM_WITH_MODEL
  tf2_shm_model *model = NULL;
#endif

  CHECK(tf2_shm_buffer_open(NULL, NULL) == TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_buffer_open(&namespace_options, &buffer) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 0, -1, &result) == TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_lookup(buffer, "map", NULL, 0, 0, &result) == TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 0, 0, &result) == TF2_SHM_LISTENER_UNAVAILABLE);
  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 0, 10000000, &result) == TF2_SHM_TIMEOUT);
  CHECK(result.timestamp_ns == -1);

  writer_options.default_capacity = 3;
  CHECK(tf2_shm_writer_open(&writer_options, &writer) == TF2_SHM_INVALID_ARGUMENT && !writer);
  writer_options.default_capacity = 8;
  CHECK(tf2_shm_writer_open(&writer_options, &writer) == TF2_SHM_OK);
  CHECK(tf2_shm_writer_open(&writer_options, &other_writer) == TF2_SHM_NAMESPACE_IN_USE);
  CHECK(!other_writer && tf2_shm_writer_heartbeat(writer) == TF2_SHM_OK);
  const tf2_shm_transform_update updates[] = {
    {"map", "base", mount, 1}, {NULL, "invalid", sample, 0}, {"base", "sensor", sample, 0}
  };
  tf2_shm_status statuses[3];
  CHECK(tf2_shm_writer_insert_batch(writer, NULL, 0, NULL) == TF2_SHM_OK);
  CHECK(tf2_shm_writer_insert_batch(writer, updates, 3, NULL) == TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_writer_insert_batch(writer, updates, 3, statuses) == TF2_SHM_OK);
  CHECK(statuses[0] == TF2_SHM_OK && statuses[1] == TF2_SHM_INVALID_ARGUMENT &&
    statuses[2] == TF2_SHM_OK);
  CHECK(tf2_shm_writer_insert(writer, "base", "sensor", &sample, 0) == TF2_SHM_DUPLICATE);
  sample.timestamp_ns = 30;
  sample.translation[0] = 3.0;
  CHECK(tf2_shm_writer_insert(writer, "base", "sensor", &sample, 0) == TF2_SHM_OK);
  sample.timestamp_ns = 20;
  CHECK(tf2_shm_writer_insert(writer, "base", "sensor", &sample, 0) == TF2_SHM_OLDER);

  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 20, 0, &result) == TF2_SHM_OK);
  CHECK(result.timestamp_ns == 20 && near(result.translation[0], 7.0));
  CHECK(near(result.translation[1], 2.0) && near(result.translation[2], 3.0));
  CHECK(near(result.quaternion_xyzw[2], 0.6) && near(result.quaternion_xyzw[3], 0.8));
  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 40, 0, &result) == TF2_SHM_FUTURE);
  CHECK(result.timestamp_ns == 20);

  CHECK(tf2_shm_writer_reset(writer) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "map", "base", 0, 0, &result) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "map", "sensor", 0, 0, &result) == TF2_SHM_EMPTY);
  tf2_shm_buffer_stop(buffer);
  CHECK(tf2_shm_lookup(buffer, "map", "base", 0, 0, &result) == TF2_SHM_STOPPED);
  tf2_shm_writer_destroy(writer);
  writer = NULL;
  const tf2_shm_direct_edge edges[] = {{.parent = "base", .child = "sensor", .capacity = 4}};
  CHECK(tf2_shm_ring_writer_open(&namespace_options, "base", "sensor", &direct) ==
    TF2_SHM_LISTENER_UNAVAILABLE);
  CHECK(!direct);
  CHECK(tf2_shm_writer_open_with_direct_edges(&writer_options, edges, 1, &writer) == TF2_SHM_OK);
  CHECK(tf2_shm_writer_insert(writer, "base", "sensor", &sample, 0) == TF2_SHM_DELEGATED);
  CHECK(tf2_shm_writer_insert(writer, "base", "sensor", &sample, 1) == TF2_SHM_CONFLICT);
  CHECK(tf2_shm_ring_writer_open(&namespace_options, "other", "sensor", &direct) ==
    TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_ring_writer_open(&namespace_options, "base", "sensor", &direct) == TF2_SHM_OK);
  CHECK(tf2_shm_ring_writer_open(&namespace_options, "base", "sensor", &other_direct) ==
    TF2_SHM_BUSY);
  CHECK(!other_direct);
  CHECK(tf2_shm_ring_writer_insert(direct, &sample) == TF2_SHM_OK);
  tf2_shm_buffer_destroy(buffer);
  buffer = NULL;
  CHECK(tf2_shm_buffer_open(&namespace_options, &buffer) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "base", "sensor", 20, 0, &result) == TF2_SHM_OK);
  CHECK(near(result.translation[0], 3.0));
  tf2_shm_ring_writer_destroy(direct);
  direct = NULL;
  CHECK(tf2_shm_ring_writer_open(&namespace_options, "base", "sensor", &direct) == TF2_SHM_OK);
  CHECK(tf2_shm_ring_writer_insert(direct, &sample) == TF2_SHM_DUPLICATE);
  CHECK(strcmp(tf2_shm_status_string(TF2_SHM_TIMEOUT), "timeout") == 0);
#ifdef TF2_SHM_WITH_MODEL
  CHECK(tf2_shm_model_create(&model) == TF2_SHM_OK);
  CHECK(tf2_shm_model_load_file(model, "absent.yaml", NULL) == TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_model_add(model, "old_parent", "tool", &sample) == TF2_SHM_OK);
  CHECK(tf2_shm_model_add(model, "base", "tool", &mount) == TF2_SHM_OK);
  CHECK(tf2_shm_model_add(model, "tool", "base", &mount) == TF2_SHM_INVALID_ARGUMENT);
  if (tf2_shm_model_supports("json")) {
    CHECK(tf2_shm_model_load_string(model,
      "{\"static_transforms\":[{\"parent\":\"tool\",\"child\":\"cam\",\"xyz\":[1,0,0]}]}",
      "json", NULL) == TF2_SHM_OK);
  }
  CHECK(tf2_shm_model_apply(model, writer) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "base", "tool", 1, 0, &result) == TF2_SHM_OK);
  CHECK(near(result.translation[0], 5.0));
  if (tf2_shm_model_supports("json")) {
    CHECK(tf2_shm_lookup(buffer, "base", "cam", 1, 0, &result) == TF2_SHM_OK);
    CHECK(near(result.translation[0], 6.0));
  }
#endif
  tf2_shm_ring_writer_destroy(direct);
  direct = NULL;
  tf2_shm_writer_destroy(writer);
  writer = NULL;
  // Two dynamic parents, one detection, and the three-frame static chain.
  writer_options.max_frames = 6;
  const char *prefixes[] = {"tag_"};
  const tf2_shm_transform_queue queue = {"camera", prefixes, 1, 16, 8, 3};
  CHECK(tf2_shm_writer_open_with_inputs(&writer_options, NULL, 0, &queue, 1, &writer) == TF2_SHM_OK);
  CHECK(tf2_shm_transform_writer_open(&namespace_options, "camera", &camera) == TF2_SHM_OK);
  CHECK(tf2_shm_transform_writer_try_enqueue(camera, "front", "tag_1", &mount) == TF2_SHM_OK);
  CHECK(tf2_shm_transform_writer_try_enqueue_static(camera, "base", "tag_mount", NULL) ==
    TF2_SHM_INVALID_ARGUMENT);
  CHECK(tf2_shm_transform_writer_try_enqueue_static(camera, "base", "tag_mount", &mount) ==
    TF2_SHM_OK);
  const tf2_shm_transform_update obs[] = {
    {"tag_mount", "tag_sensor", mount, 1}, {"rear", "tag_1", sample, 0}
  };
  CHECK(tf2_shm_transform_writer_try_enqueue_batch(camera, obs, 2) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "base", "tag_sensor", 9999, 1000000000, &result) == TF2_SHM_OK);
  CHECK(tf2_shm_lookup(buffer, "rear", "tag_1", sample.timestamp_ns, 1000000000, &result) == TF2_SHM_OK);
  tf2_shm_queue_stats stats;
  CHECK(tf2_shm_writer_queue_stats(writer, "camera", &stats) == TF2_SHM_OK);
  CHECK(stats.accepted == 4 && stats.depth == 0 && stats.children == 3);
  exit_code = 0;

cleanup:
  tf2_shm_transform_writer_destroy(camera);
#ifdef TF2_SHM_WITH_MODEL
  tf2_shm_model_destroy(model);
#endif
  tf2_shm_ring_writer_destroy(other_direct);
  tf2_shm_ring_writer_destroy(direct);
  tf2_shm_writer_destroy(other_writer);
  tf2_shm_writer_destroy(writer);
  tf2_shm_buffer_destroy(buffer);
  return exit_code;
}
