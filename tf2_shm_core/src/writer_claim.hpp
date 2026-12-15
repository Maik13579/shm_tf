// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <string>
#include <system_error>

namespace tf2_shm::detail
{
/// Map the very same object whose descriptor holds the exclusive lifetime lock.
class WriterClaim
{
public:
  explicit WriterClaim(const std::string & name)
  : fd_(shm_open(name.c_str(), O_RDWR | O_CLOEXEC, 0))
  {
    if (fd_ < 0) {throw std::system_error(errno, std::generic_category(), "open " + name);}
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      const auto error = errno;
      close(fd_);
      throw std::system_error(error == EWOULDBLOCK ? EBUSY : error,
              std::generic_category(), "claim " + name);
    }
  }

  ~WriterClaim() {close(fd_);}
  WriterClaim(const WriterClaim &) = delete;
  WriterClaim & operator=(const WriterClaim &) = delete;
  int fd() const noexcept {return fd_;}

private:
  int fd_;
};
}  // namespace tf2_shm::detail
