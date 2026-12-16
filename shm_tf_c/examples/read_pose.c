/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Read map-from-sensor from an independent writer.
 */

#include "shm_tf_c/shm_tf.h"

#include <stdio.h>

int main(int argc, char **argv)
{
  const shm_tf_namespace_options options = {
    .shm_namespace = argc > 1 ? argv[1] : "standalone_demo",
    .domain_id = 0,
    .use_domain_id = 1,
  };
  shm_tf_buffer *buffer = NULL;
  shm_tf_status status = shm_tf_buffer_open(&options, &buffer);
  if (status != SHM_TF_OK) {
    fprintf(stderr, "%s\n", shm_tf_status_string(status));
    return 1;
  }
  shm_tf_pose pose;
  status = shm_tf_lookup(buffer, "map", "sensor", 0, INT64_C(2000000000), &pose);
  shm_tf_buffer_destroy(buffer);
  if (status != SHM_TF_OK) {
    fprintf(stderr, "%s\n", shm_tf_status_string(status));
    return 1;
  }
  printf("%.6f %.6f %.6f\n", pose.translation[0], pose.translation[1], pose.translation[2]);
  return 0;
}
