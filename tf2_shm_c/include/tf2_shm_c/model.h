/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef TF2_SHM_C_MODEL_H_
#define TF2_SHM_C_MODEL_H_

#include "tf2_shm_c/tf2_shm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TF2_SHM_MODEL_API __attribute__((visibility("default")))

typedef struct tf2_shm_model tf2_shm_model;

/** Check whether a format (urdf, yaml, yml, json) is compiled in. */
TF2_SHM_MODEL_API int tf2_shm_model_supports(const char *format);

/** Create an empty static model. Serialize all access to the returned handle. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_create(tf2_shm_model **out);

/** Merge a file or description. Later definitions replace earlier edges by child.
 *  A NULL prefix means no prefix.
 *  Parsing or merge failure leaves the existing model unchanged. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_load_file(
  tf2_shm_model *model, const char *path, const char *prefix);
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_load_string(
  tf2_shm_model *model, const char *text, const char *format, const char *prefix);

/** Set or replace a child's fixed pose. The timestamp is ignored. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_add(
  tf2_shm_model *model, const char *parent, const char *child, const tf2_shm_pose *pose);

/** Merge an already parsed model. Later definitions win by child. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_merge(
  tf2_shm_model *model, const tf2_shm_model *other);

/** Return the edge count. The model must remain alive while reading edges. */
TF2_SHM_MODEL_API size_t tf2_shm_model_size(const tf2_shm_model *model);

/** Read one edge. Names are borrowed until the next mutation or destruction. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_get(
  const tf2_shm_model *model, size_t index, tf2_shm_transform_update *out);

/** Validate against the writer and submit a single batch. Storage errors can be partial. */
TF2_SHM_MODEL_API tf2_shm_status tf2_shm_model_apply(
  const tf2_shm_model *model, tf2_shm_writer *writer);

/** Free the model without affecting the writer. NULL is accepted. */
TF2_SHM_MODEL_API void tf2_shm_model_destroy(tf2_shm_model *model);

#undef TF2_SHM_MODEL_API
#ifdef __cplusplus
}
#endif
#endif
