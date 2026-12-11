// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Relay a single shared futex into poll on kernels without futex_waitv.

#include <errno.h>
#include <linux/futex.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <sys/eventfd.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

struct reader_wait
{
  const void *address;
  uint32_t expected;
  const struct timespec *deadline;
  int ready;
  int error;
};

static void *read_futex(void *argument)
{
  struct reader_wait *request = argument;
  // The cancellation window contains only a raw syscall and plain stack data.
  // Keep this in C with unwind information and without locks or C++ lifetimes.
  pthread_setcanceltype(PTHREAD_CANCEL_ASYNCHRONOUS, NULL);
  long result = syscall(SYS_futex, request->address, FUTEX_WAIT_BITSET,
      request->expected, request->deadline, NULL, FUTEX_BITSET_MATCH_ANY);
  int error = result < 0 ? errno : 0;
  pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, NULL);
  request->error = error;
  while (eventfd_write(request->ready, 1) < 0 && errno == EINTR) {}
  return NULL;
}

// Stop and join the helper before its request, mapping, or eventfd can go away.
int tf2_shm_wait_single(const void *address, uint32_t expected,
  const struct timespec *deadline, int stop_fd, int cancel_fd)
{
  int ready = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
  if (ready < 0) {return errno;}
  struct reader_wait request = {address, expected, deadline, ready, 0};
  pthread_t thread;
  int error = pthread_create(&thread, NULL, read_futex, &request);
  if (!error) {
    struct pollfd watches[] = {{ready, POLLIN, 0}, {stop_fd, POLLIN, 0}, {cancel_fd, POLLIN, 0}};
    int result = poll(watches, 3, -1);
    error = result < 0 ? errno : 0;
    if (!(watches[0].revents & POLLIN)) {pthread_cancel(thread);}
    pthread_join(thread, NULL);
    if (watches[0].revents & POLLIN) {error = request.error;}
  }
  close(ready);
  return error;
}
