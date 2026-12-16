// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

#include <cmath>

using namespace c_api;

shm_tf_status shm_tf_pose_normalize(shm_tf_pose * pose)
{
  if (!pose) {return SHM_TF_INVALID_ARGUMENT;}
  auto value = native_pose(*pose);
  if (!value.normalize()) {return SHM_TF_INVALID_ARGUMENT;}
  *pose = export_pose(value, pose->timestamp_ns);
  return SHM_TF_OK;
}

// As in the native API, the following operations take unit quaternions.
shm_tf_status shm_tf_pose_inverse(const shm_tf_pose * pose, shm_tf_pose * out)
{
  if (!pose || !out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = export_pose(native_pose(*pose).inverse(), pose->timestamp_ns);
  return SHM_TF_OK;
}

shm_tf_status shm_tf_pose_compose(const shm_tf_pose * lhs, const shm_tf_pose * rhs,
  shm_tf_pose * out)
{
  if (!lhs || !rhs || !out) {return SHM_TF_INVALID_ARGUMENT;}
  *out = export_pose(native_pose(*lhs) * native_pose(*rhs), lhs->timestamp_ns);
  return SHM_TF_OK;
}

shm_tf_status shm_tf_pose_interpolate(const shm_tf_pose * first, const shm_tf_pose * second,
  double fraction, shm_tf_pose * out)
{
  if (!first || !second || !out || !(fraction >= 0 && fraction <= 1)) {
    return SHM_TF_INVALID_ARGUMENT;
  }
  const long double start = first->timestamp_ns;
  const auto stamp = std::round(start + fraction * (second->timestamp_ns - start));
  const auto rounded = stamp >= INT64_MAX ? INT64_MAX :
    (stamp <= INT64_MIN ? INT64_MIN : static_cast<int64_t>(stamp));
  *out = export_pose(native_pose(*first).interpolate(native_pose(*second), fraction), rounded);
  return SHM_TF_OK;
}

shm_tf_status shm_tf_pose_apply(const shm_tf_pose * pose, const double point[3], double out[3])
{
  if (!pose || !point || !out) {return SHM_TF_INVALID_ARGUMENT;}
  Eigen::Map<Eigen::Vector3d> result(out);
  result = native_pose(*pose).apply(Eigen::Map<const Eigen::Vector3d>(point));
  return SHM_TF_OK;
}

shm_tf_status shm_tf_pose_matrix(const shm_tf_pose * pose, shm_tf_matrix * out)
{
  if (!pose || !out) {return SHM_TF_INVALID_ARGUMENT;}
  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> matrix(out->values);
  matrix = native_pose(*pose).matrix();
  out->timestamp_ns = pose->timestamp_ns;
  return SHM_TF_OK;
}
