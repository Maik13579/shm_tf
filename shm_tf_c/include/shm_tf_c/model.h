/* Copyright 2026 Maik Knof
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef SHM_TF_C_MODEL_H_
#define SHM_TF_C_MODEL_H_

#include "shm_tf_c/shm_tf.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SHM_TF_MODEL_API __attribute__((visibility("default")))

typedef struct shm_tf_model shm_tf_model;

/** Check whether a format (urdf, yaml, yml, json) is compiled in. */
SHM_TF_MODEL_API int shm_tf_model_supports(const char *format);

/** Create an empty static model. Serialize all access to the returned handle. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_create(shm_tf_model **out);

/** Merge a file or description. Later definitions replace earlier edges by child.
 *  A NULL prefix means no prefix.
 *  Parsing or merge failure leaves the existing model unchanged. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_load_file(
  shm_tf_model *model, const char *path, const char *prefix);
SHM_TF_MODEL_API shm_tf_status shm_tf_model_load_string(
  shm_tf_model *model, const char *text, const char *format, const char *prefix);

/** Set or replace a child's fixed pose. The timestamp is ignored. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_add(
  shm_tf_model *model, const char *parent, const char *child, const shm_tf_pose *pose);

/** Merge an already parsed model. Later definitions win by child. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_merge(
  shm_tf_model *model, const shm_tf_model *other);

/** Return the edge count. The model must remain alive while reading edges. */
SHM_TF_MODEL_API size_t shm_tf_model_size(const shm_tf_model *model);

/** Read one edge. Names are borrowed until the next mutation or destruction. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_get(
  const shm_tf_model *model, size_t index, shm_tf_transform_update *out);

/** Validate against the writer and submit a single batch. Storage errors can be partial. */
SHM_TF_MODEL_API shm_tf_status shm_tf_model_apply(
  const shm_tf_model *model, shm_tf_writer *writer);

/** Free the model without affecting the writer. NULL is accepted. */
SHM_TF_MODEL_API void shm_tf_model_destroy(shm_tf_model *model);

#undef SHM_TF_MODEL_API
#ifdef __cplusplus
}
#endif
#endif
