// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Read a transform from shared memory and print it as text.

#include <iostream>

#include "shm_tf_core/buffer.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3 || argc > 6) {
    std::cerr << "Usage: shm_tf_echo TARGET SOURCE [TIMESTAMP_NS [DOMAIN_ID [SHM_NAMESPACE]]]\n";
    return 2;
  }
  try {
    shm_tf::BufferOptions options;
    if (argc >= 5) {options.domain_id = std::stoull(argv[4]);}
    if (argc >= 6) {options.shm_namespace = argv[5];}
    const auto time = argc >= 4 ? std::stoll(argv[3]) : 0;
    shm_tf::Buffer buffer(options);
    const auto transform = buffer.lookupTransform(argv[1], argv[2], time, std::chrono::seconds(5));
    if (transform) {
      std::cout << transform.timestamp << ' ' << transform.pose.translation.transpose() << ' ' <<
        transform.pose.rotation.coeffs().transpose() << '\n';
      return 0;
    }
    std::cerr << shm_tf::describe(transform.status) << '\n';
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
  }
  return 1;
}
