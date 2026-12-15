// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

#include <cmath>

using namespace c_api;

tf2_shm_status tf2_shm_pose_normalize(tf2_shm_pose * pose)
{
  if (!pose) {return TF2_SHM_INVALID_ARGUMENT;}
  auto value = native_pose(*pose);
  if (!value.normalize()) {return TF2_SHM_INVALID_ARGUMENT;}
  *pose = export_pose(value, pose->timestamp_ns);
  return TF2_SHM_OK;
}

// As in the native API, the following operations take unit quaternions.
tf2_shm_status tf2_shm_pose_inverse(const tf2_shm_pose * pose, tf2_shm_pose * out)
{
  if (!pose || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = export_pose(native_pose(*pose).inverse(), pose->timestamp_ns);
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_pose_compose(const tf2_shm_pose * lhs, const tf2_shm_pose * rhs,
  tf2_shm_pose * out)
{
  if (!lhs || !rhs || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = export_pose(native_pose(*lhs) * native_pose(*rhs), lhs->timestamp_ns);
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_pose_interpolate(const tf2_shm_pose * first, const tf2_shm_pose * second,
  double fraction, tf2_shm_pose * out)
{
  if (!first || !second || !out || !(fraction >= 0 && fraction <= 1)) {
    return TF2_SHM_INVALID_ARGUMENT;
  }
  const long double start = first->timestamp_ns;
  const auto stamp = std::round(start + fraction * (second->timestamp_ns - start));
  const auto rounded = stamp >= INT64_MAX ? INT64_MAX :
    (stamp <= INT64_MIN ? INT64_MIN : static_cast<int64_t>(stamp));
  *out = export_pose(native_pose(*first).interpolate(native_pose(*second), fraction), rounded);
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_pose_apply(const tf2_shm_pose * pose, const double point[3], double out[3])
{
  if (!pose || !point || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  Eigen::Map<Eigen::Vector3d> result(out);
  result = native_pose(*pose).apply(Eigen::Map<const Eigen::Vector3d>(point));
  return TF2_SHM_OK;
}

tf2_shm_status tf2_shm_pose_matrix(const tf2_shm_pose * pose, tf2_shm_matrix * out)
{
  if (!pose || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::RowMajor>> matrix(out->values);
  matrix = native_pose(*pose).matrix();
  out->timestamp_ns = pose->timestamp_ns;
  return TF2_SHM_OK;
}
