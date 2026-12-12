/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 * Maintainer: Maik Knof
 */

/** @file
 *  @brief Read map-from-sensor from an independent writer.
 */

#include "tf2_shm_c/tf2_shm.h"

#include <stdio.h>

int main(int argc, char **argv)
{
  const tf2_shm_namespace_options options = {
    .shm_namespace = argc > 1 ? argv[1] : "standalone_demo",
    .domain_id = 0,
    .use_domain_id = 1,
  };
  tf2_shm_buffer *buffer = NULL;
  tf2_shm_status status = tf2_shm_buffer_open(&options, &buffer);
  if (status != TF2_SHM_OK) {
    fprintf(stderr, "%s\n", tf2_shm_status_string(status));
    return 1;
  }
  tf2_shm_pose pose;
  status = tf2_shm_lookup(buffer, "map", "sensor", 0, INT64_C(2000000000), &pose);
  tf2_shm_buffer_destroy(buffer);
  if (status != TF2_SHM_OK) {
    fprintf(stderr, "%s\n", tf2_shm_status_string(status));
    return 1;
  }
  printf("%.6f %.6f %.6f\n", pose.translation[0], pose.translation[1], pose.translation[2]);
  return 0;
}
