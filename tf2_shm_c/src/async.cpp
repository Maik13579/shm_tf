// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "internal.hpp"

#include <thread>

using namespace c_api;

using tf2_shm::Result;
using tf2_shm::Status;
using tf2_shm::AsyncWaiter;
using tf2_shm::Buffer;

tf2_shm_status tf2_shm_cancellation_create(tf2_shm_cancellation ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  return call_native([&] {
    *out = new tf2_shm_cancellation;
    return TF2_SHM_OK;
  });
}

void tf2_shm_cancel(tf2_shm_cancellation * token) {if (token) {token->impl.cancel();}}
int tf2_shm_cancelled(const tf2_shm_cancellation * token) {return token && token->impl.cancelled();}
int tf2_shm_cancellation_fd(const tf2_shm_cancellation * token)
{
  return token ? token->impl.descriptor() : -1;
}
void tf2_shm_cancellation_destroy(tf2_shm_cancellation * token) {delete token;}

// The shared worker can still be probing when a request is erased. Keep its
// inputs alive independently of both C handles. Never invoke user code here.
struct RequestState
{
  RequestState(const tf2_shm_buffer & b, const tf2_shm_query & q, int64_t timeout)
  : until(deadline(timeout)), buffer(b.impl), target(q.target), source(q.source),
    fixed(q.fixed ? q.fixed : ""), full(q.fixed != nullptr),
    target_time(q.fixed ? q.target_time_ns : 0), source_time(q.source_time_ns) {}

  Buffer::LookupObservation probe() const
  {
    return full ? buffer->observeLookup(target, target_time, source, source_time, fixed) :
           buffer->observeLookup(target, source, source_time);
  }

  void finish(const Result & value)
  {
    std::lock_guard lock(mutex);
    if (result) {return;}
    result = value;
    done.cancel();
  }

  // The native waiter hands off requests when vector waits are unavailable
  // or its watch set is full. Preserve the original deadline on that path.
  void fallback()
  {
    std::lock_guard lock(mutex);
    if (result) {return;}
    try {
      thread = std::thread([this] {
        try {
          const auto remaining = until - std::chrono::steady_clock::now();
          if (remaining <= Buffer::Timeout::zero()) {finish(Status::timeout); return;}
          finish(full ?
            buffer->lookupTransform(target, target_time, source, source_time, fixed, remaining, &stop) :
            buffer->lookupTransform(target, source, source_time, remaining, &stop));
        } catch (const std::exception &) {
          finish(Status::wait_error);
        }
      });
    } catch (const std::exception &) {
      result = Result{Status::wait_error};
      done.cancel();
    }
  }

  tf2_shm::Deadline until;
  std::shared_ptr<Buffer> buffer;
  std::string target, source, fixed;
  bool full;
  int64_t target_time, source_time;
  std::mutex mutex;
  std::optional<Result> result;
  tf2_shm::Cancellation done, stop;
  std::thread thread;
};

struct tf2_shm_request
{
  explicit tf2_shm_request(std::shared_ptr<RequestState> input) : state(std::move(input)) {}

  ~tf2_shm_request()
  {
    tf2_shm_request_cancel(this);
    // finish() and fallback() serialize on the same lock. After cancellation
    // no new fallback thread can start.
    if (state->thread.joinable()) {state->thread.join();}
  }

  std::shared_ptr<RequestState> state;
  std::shared_ptr<AsyncWaiter> waiter;
  AsyncWaiter::Id id{AsyncWaiter::nextId()};
};

tf2_shm_status tf2_shm_lookup_async(const tf2_shm_buffer * buffer, const tf2_shm_query * query,
  int64_t timeout, tf2_shm_request ** out)
{
  if (!out) {return TF2_SHM_INVALID_ARGUMENT;}
  *out = nullptr;
  if (!buffer || !valid(query) || timeout < 0) {return TF2_SHM_INVALID_ARGUMENT;}
  return call_native([&] {
    auto state = std::make_shared<RequestState>(*buffer, *query, timeout);
    auto request = std::make_unique<tf2_shm_request>(state);
    auto initial = state->probe();
    if (!timeout || !initial.retryable) {
      state->finish(initial.result);
    } else {
      std::lock_guard lock(buffer->mutex);
      if (!buffer->waiter) {buffer->waiter = buffer->impl->asyncWaiter();}
      request->waiter = buffer->waiter;
      if (!request->waiter || !request->waiter->add(request->id, state->until,
        [state] {return state->probe();},
        [state](std::optional<Result> result) {
          if (result) {state->finish(*result);} else {state->fallback();}
        }))
      {
        state->fallback();
      }
    }
    *out = request.release();
    return TF2_SHM_OK;
  });
}

int tf2_shm_request_fd(const tf2_shm_request * request)
{
  return request ? request->state->done.descriptor() : -1;
}

tf2_shm_status tf2_shm_request_result(const tf2_shm_request * request, tf2_shm_pose * out)
{
  if (!request || !out) {return TF2_SHM_INVALID_ARGUMENT;}
  std::lock_guard lock(request->state->mutex);
  const auto & result = request->state->result;
  if (!result) {return TF2_SHM_PENDING;}
  return export_result(*result, out);
}

void tf2_shm_request_cancel(tf2_shm_request * request)
{
  if (!request) {return;}
  request->state->finish(Status::cancelled);
  request->state->stop.cancel();
  if (request->waiter) {request->waiter->erase(request->id);}
}

void tf2_shm_request_destroy(tf2_shm_request * request) {delete request;}
