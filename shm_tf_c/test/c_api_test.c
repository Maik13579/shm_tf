/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Check statuses, pose conversion, interpolation, and writer lifecycle from C.
 */

#include "shm_tf_c/shm_tf.h"
#ifdef SHM_TF_WITH_MODEL
#include "shm_tf_c/model.h"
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
  const shm_tf_namespace_options namespace_options = {
    .shm_namespace = namespace_name, .use_domain_id = 1
  };
  shm_tf_writer_options writer_options = {
    .namespace_options = namespace_options, .max_frames = 4, .default_capacity = 8
  };
  shm_tf_buffer *buffer = NULL;
  shm_tf_writer *writer = NULL;
  shm_tf_writer *other_writer = NULL;
  shm_tf_transform_writer *camera = NULL;
  shm_tf_ring_writer *direct = NULL;
  shm_tf_ring_writer *other_direct = NULL;
  const shm_tf_pose mount = {1, {5.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0}};
  shm_tf_pose sample = {10, {1.0, 2.0, 3.0}, {0.0, 0.0, 0.6, 0.8}};
  shm_tf_pose result = {.timestamp_ns = -1};
  int exit_code = 1;
#ifdef SHM_TF_WITH_MODEL
  shm_tf_model *model = NULL;
#endif

  CHECK(shm_tf_buffer_open(NULL, NULL) == SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_buffer_open(&namespace_options, &buffer) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "map", "sensor", 0, -1, &result) == SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_lookup(buffer, "map", NULL, 0, 0, &result) == SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_lookup(buffer, "map", "sensor", 0, 0, &result) == SHM_TF_LISTENER_UNAVAILABLE);
  CHECK(shm_tf_lookup(buffer, "map", "sensor", 0, 10000000, &result) == SHM_TF_TIMEOUT);
  CHECK(result.timestamp_ns == -1);

  writer_options.default_capacity = 3;
  CHECK(shm_tf_writer_open(&writer_options, &writer) == SHM_TF_INVALID_ARGUMENT && !writer);
  writer_options.default_capacity = 8;
  CHECK(shm_tf_writer_open(&writer_options, &writer) == SHM_TF_OK);
  CHECK(shm_tf_writer_open(&writer_options, &other_writer) == SHM_TF_NAMESPACE_IN_USE);
  CHECK(!other_writer && shm_tf_writer_heartbeat(writer) == SHM_TF_OK);
  const shm_tf_transform_update updates[] = {
    {"map", "base", mount, 1}, {NULL, "invalid", sample, 0}, {"base", "sensor", sample, 0}
  };
  shm_tf_status statuses[3];
  CHECK(shm_tf_writer_insert_batch(writer, NULL, 0, NULL) == SHM_TF_OK);
  CHECK(shm_tf_writer_insert_batch(writer, updates, 3, NULL) == SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_writer_insert_batch(writer, updates, 3, statuses) == SHM_TF_OK);
  CHECK(statuses[0] == SHM_TF_OK && statuses[1] == SHM_TF_INVALID_ARGUMENT &&
    statuses[2] == SHM_TF_OK);
  CHECK(shm_tf_writer_insert(writer, "base", "sensor", &sample, 0) == SHM_TF_DUPLICATE);
  sample.timestamp_ns = 30;
  sample.translation[0] = 3.0;
  CHECK(shm_tf_writer_insert(writer, "base", "sensor", &sample, 0) == SHM_TF_OK);
  sample.timestamp_ns = 20;
  CHECK(shm_tf_writer_insert(writer, "base", "sensor", &sample, 0) == SHM_TF_OLDER);

  CHECK(shm_tf_lookup(buffer, "map", "sensor", 20, 0, &result) == SHM_TF_OK);
  CHECK(result.timestamp_ns == 20 && near(result.translation[0], 7.0));
  CHECK(near(result.translation[1], 2.0) && near(result.translation[2], 3.0));
  CHECK(near(result.quaternion_xyzw[2], 0.6) && near(result.quaternion_xyzw[3], 0.8));
  CHECK(shm_tf_lookup(buffer, "map", "sensor", 40, 0, &result) == SHM_TF_FUTURE);
  CHECK(result.timestamp_ns == 20);

  CHECK(shm_tf_writer_reset(writer) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "map", "base", 0, 0, &result) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "map", "sensor", 0, 0, &result) == SHM_TF_EMPTY);
  shm_tf_buffer_stop(buffer);
  CHECK(shm_tf_lookup(buffer, "map", "base", 0, 0, &result) == SHM_TF_STOPPED);
  shm_tf_writer_destroy(writer);
  writer = NULL;
  const shm_tf_direct_edge edges[] = {{.parent = "base", .child = "sensor", .capacity = 4}};
  CHECK(shm_tf_ring_writer_open(&namespace_options, "base", "sensor", &direct) ==
    SHM_TF_LISTENER_UNAVAILABLE);
  CHECK(!direct);
  CHECK(shm_tf_writer_open_with_direct_edges(&writer_options, edges, 1, &writer) == SHM_TF_OK);
  CHECK(shm_tf_writer_insert(writer, "base", "sensor", &sample, 0) == SHM_TF_DELEGATED);
  CHECK(shm_tf_writer_insert(writer, "base", "sensor", &sample, 1) == SHM_TF_CONFLICT);
  CHECK(shm_tf_ring_writer_open(&namespace_options, "other", "sensor", &direct) ==
    SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_ring_writer_open(&namespace_options, "base", "sensor", &direct) == SHM_TF_OK);
  CHECK(shm_tf_ring_writer_open(&namespace_options, "base", "sensor", &other_direct) ==
    SHM_TF_BUSY);
  CHECK(!other_direct);
  CHECK(shm_tf_ring_writer_insert(direct, &sample) == SHM_TF_OK);
  shm_tf_buffer_destroy(buffer);
  buffer = NULL;
  CHECK(shm_tf_buffer_open(&namespace_options, &buffer) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "base", "sensor", 20, 0, &result) == SHM_TF_OK);
  CHECK(near(result.translation[0], 3.0));
  shm_tf_ring_writer_destroy(direct);
  direct = NULL;
  CHECK(shm_tf_ring_writer_open(&namespace_options, "base", "sensor", &direct) == SHM_TF_OK);
  CHECK(shm_tf_ring_writer_insert(direct, &sample) == SHM_TF_DUPLICATE);
  CHECK(strcmp(shm_tf_status_string(SHM_TF_TIMEOUT), "timeout") == 0);
#ifdef SHM_TF_WITH_MODEL
  CHECK(shm_tf_model_create(&model) == SHM_TF_OK);
  CHECK(shm_tf_model_load_file(model, "absent.yaml", NULL) == SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_model_add(model, "old_parent", "tool", &sample) == SHM_TF_OK);
  CHECK(shm_tf_model_add(model, "base", "tool", &mount) == SHM_TF_OK);
  CHECK(shm_tf_model_add(model, "tool", "base", &mount) == SHM_TF_INVALID_ARGUMENT);
  if (shm_tf_model_supports("json")) {
    CHECK(shm_tf_model_load_string(model,
      "{\"static_transforms\":[{\"parent\":\"tool\",\"child\":\"cam\",\"xyz\":[1,0,0]}]}",
      "json", NULL) == SHM_TF_OK);
  }
  CHECK(shm_tf_model_apply(model, writer) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "base", "tool", 1, 0, &result) == SHM_TF_OK);
  CHECK(near(result.translation[0], 5.0));
  if (shm_tf_model_supports("json")) {
    CHECK(shm_tf_lookup(buffer, "base", "cam", 1, 0, &result) == SHM_TF_OK);
    CHECK(near(result.translation[0], 6.0));
  }
#endif
  shm_tf_ring_writer_destroy(direct);
  direct = NULL;
  shm_tf_writer_destroy(writer);
  writer = NULL;
  // Two dynamic parents, one detection, and the three-frame static chain.
  writer_options.max_frames = 6;
  const char *prefixes[] = {"tag_"};
  const shm_tf_transform_queue queue = {"camera", prefixes, 1, 16, 8, 3};
  CHECK(shm_tf_writer_open_with_inputs(&writer_options, NULL, 0, &queue, 1, &writer) == SHM_TF_OK);
  CHECK(shm_tf_transform_writer_open(&namespace_options, "camera", &camera) == SHM_TF_OK);
  CHECK(shm_tf_transform_writer_try_enqueue(camera, "front", "tag_1", &mount) == SHM_TF_OK);
  CHECK(shm_tf_transform_writer_try_enqueue_static(camera, "base", "tag_mount", NULL) ==
    SHM_TF_INVALID_ARGUMENT);
  CHECK(shm_tf_transform_writer_try_enqueue_static(camera, "base", "tag_mount", &mount) ==
    SHM_TF_OK);
  const shm_tf_transform_update obs[] = {
    {"tag_mount", "tag_sensor", mount, 1}, {"rear", "tag_1", sample, 0}
  };
  CHECK(shm_tf_transform_writer_try_enqueue_batch(camera, obs, 2) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "base", "tag_sensor", 9999, 1000000000, &result) == SHM_TF_OK);
  CHECK(shm_tf_lookup(buffer, "rear", "tag_1", sample.timestamp_ns, 1000000000, &result) == SHM_TF_OK);
  shm_tf_queue_stats stats;
  CHECK(shm_tf_writer_queue_stats(writer, "camera", &stats) == SHM_TF_OK);
  CHECK(stats.accepted == 4 && stats.depth == 0 && stats.children == 3);
  exit_code = 0;

cleanup:
  shm_tf_transform_writer_destroy(camera);
#ifdef SHM_TF_WITH_MODEL
  shm_tf_model_destroy(model);
#endif
  shm_tf_ring_writer_destroy(other_direct);
  shm_tf_ring_writer_destroy(direct);
  shm_tf_writer_destroy(other_writer);
  shm_tf_writer_destroy(writer);
  shm_tf_buffer_destroy(buffer);
  return exit_code;
}
