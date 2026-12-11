// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Wake asynchronous readers in either their futex or discovery wait.

#include "tf2_shm_core/cancellation.hpp"

#include <cerrno>
#include <climits>
#include <linux/futex.h>
#include <sys/eventfd.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <system_error>

namespace tf2_shm
{
Cancellation::Cancellation() : descriptor_(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC))
{
  if (descriptor_ < 0) {throw std::system_error(errno, std::generic_category(), "eventfd");}
}

Cancellation::~Cancellation() {close(descriptor_);}

void Cancellation::cancel() noexcept
{
  if (word_.exchange(1, std::memory_order_acq_rel)) {return;}
  syscall(SYS_futex, &word_, FUTEX_WAKE, INT_MAX, nullptr, nullptr, 0);
  while (eventfd_write(descriptor_, 1) < 0 && errno == EINTR) {}
}
}  // namespace tf2_shm
