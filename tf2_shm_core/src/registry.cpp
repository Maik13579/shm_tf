// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Create, publish, and retire shared discovery and registry objects.

#include "registry_internal.hpp"
#include "queue_internal.hpp"
#include "ring_internal.hpp"
#include "tf2_shm_core/detail/trace.hpp"

#include <sys/file.h>
#include <sys/inotify.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <new>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace tf2_shm
{
namespace
{
constexpr auto relaxed = std::memory_order_relaxed;
constexpr auto acquire = std::memory_order_acquire;
constexpr auto release = std::memory_order_release;

bool valid_component(const std::string & name)
{
  return !name.empty() && name.size() <= 48 &&
         name.find_first_not_of(
    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string::npos;
}

std::uint64_t environment_domain_id()
{
  const char * domain = std::getenv("ROS_DOMAIN_ID");
  if (!domain || !*domain) {return 0;}
  const char * end = domain + std::strlen(domain);
  std::uint64_t id{};
  const auto parsed = std::from_chars(domain, end, id);
  if (parsed.ec != std::errc{} || parsed.ptr != end) {
    throw std::invalid_argument("ROS_DOMAIN_ID must be an unsigned decimal integer");
  }
  return id;
}

std::uint64_t random_instance()
{
  std::uint64_t instance;
  if (getrandom(&instance, sizeof(instance), 0) != sizeof(instance)) {
    throw std::system_error(errno, std::generic_category(), "getrandom");
  }
  return (instance & (online_bit - 2U)) + 1U;
}

SharedMemory open_discovery(const std::string & name, const std::string & instance)
{
  try {
    return SharedMemory::open_writer(name, sizeof(DiscoveryHeader));
  } catch (const std::system_error & error) {
    if (error.code().value() != ENOENT) {throw;}
  }
  // Existing readers can only open the stable link after initialization.
  auto temporary = SharedMemory::create(instance + "_pending", sizeof(DiscoveryHeader));
  auto * header = new (temporary.writable()) DiscoveryHeader;
  header->magic.store(discovery_magic, release);
  temporary.link_as(name);
  return SharedMemory::open_writer(name, sizeof(DiscoveryHeader));
}

std::uint32_t checked_capacity(std::uint32_t capacity)
{
  if (!capacity || capacity > max_registry_frames) {
    throw std::invalid_argument("registry.max_frames must be between 1 and 1048576");
  }
  return capacity;
}

std::size_t registry_file_size(const std::string & name)
{
  struct stat info {};
  if (stat(("/dev/shm" + name).c_str(), &info) < 0) {
    throw std::system_error(errno, std::generic_category(), "stat " + name);
  }
  if (info.st_size < static_cast<off_t>(registry_size(1)) ||
    static_cast<std::uintmax_t>(info.st_size) > registry_size(max_registry_frames))
  {
    throw std::runtime_error("invalid registry file size");
  }
  return static_cast<std::size_t>(info.st_size);
}

bool instance_file(std::string_view suffix)
{
  if (suffix.size() < 17 || suffix[16] != '_' ||
    suffix.substr(0, 16).find_first_not_of("0123456789abcdef") != std::string_view::npos)
  {
    return false;
  }
  suffix.remove_prefix(17);
  if (suffix == "queues") {return true;}
  if (suffix.substr(0, 6) == "queue_") {return detail::valid_queue_name(suffix.substr(6));}
  if (suffix == "registry" || suffix == "pending" || suffix == "direct") {return true;}
  if (suffix.substr(0, 6) == "frame_") {suffix.remove_prefix(6);}
  else if (suffix.substr(0, 7) == "static_") {suffix.remove_prefix(7);}
  else {return false;}
  return !suffix.empty() && suffix.find_first_not_of("0123456789") == std::string_view::npos;
}

void reclaim(const std::string & base, const std::string & live)
{
  const std::string prefix = base.substr(1) + "_";
  const std::string live_prefix = live.substr(1) + "_";
  std::error_code error;
  std::filesystem::directory_iterator item("/dev/shm", error), end;
  while (!error && item != end) {
    const auto name = item->path().filename().string();
    if (name.compare(0, prefix.size(), prefix) == 0 &&
      name.compare(0, live_prefix.size(), live_prefix) != 0 &&
      instance_file(std::string_view(name).substr(prefix.size())))
    {
      shm_unlink(("/" + name).c_str());
    }
    item.increment(error);
  }
}
SharedMemory recover_discovery(const std::string & base, const std::string & name,
  const std::string & instance)
{
  try {
    auto discovery = SharedMemory::open_writer(name, sizeof(DiscoveryHeader));
    auto & header = *static_cast<DiscoveryHeader *>(discovery.writable());
    if (header.magic.load(acquire) != discovery_magic || header.abi != abi_version) {
      throw std::runtime_error("incompatible stable discovery object: " + name);
    }
    const auto token = header.state.load(acquire);
    if (token & online_bit) {
      header.state.store(token & ~online_bit, release);
      notify(header.notification);
    }
    // Ownership is already exclusive. Retire the dead instance before reserving any new pages.
    reclaim(base, instance);
    return discovery;
  } catch (const std::system_error & error) {
    if (error.code().value() != ENOENT) {throw;}
  }
  reclaim(base, instance);
  return open_discovery(name, instance);
}
}  // namespace

std::string namespace_base(const NamespaceOptions & options)
{
  if (!valid_component(options.shm_prefix) || !valid_component(options.shm_namespace)) {
    throw std::invalid_argument("shared memory prefix and namespace must use 1–48 letters, digits, underscores or dashes");
  }
  // Prefix length removes ambiguity between independently chosen prefix/domain/namespace tuples.
  const std::string prefix = options.shm_prefix == "tf2_shm" ? "tf2_shm" :
    "tf2_custom_" + std::to_string(options.shm_prefix.size()) + "_" + options.shm_prefix;
  const auto domain = options.domain_id ? *options.domain_id : environment_domain_id();
  return "/" + prefix + "_" + std::to_string(domain) + "_" + options.shm_namespace;
}

std::string instance_base(const std::string & base, std::uint64_t instance)
{
  std::ostringstream result;
  result << base << '_' << std::hex << std::setfill('0') << std::setw(16) << instance;
  return result.str();
}

std::string frame_object(const std::string & base, FrameId frame)
{
  return base + "_frame_" + std::to_string(frame);
}

std::size_t registry_size(std::uint32_t max_frames) noexcept
{
  return sizeof(RegistryHeader) + sizeof(FrameDescriptor) * (std::size_t(max_frames) + 1U);
}

std::int64_t monotonic_now_ns() noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

namespace detail
{
RegistryOwner::Lease::Lease(const std::string & name)
: fd(shm_open(name.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0644))
{
  if (fd < 0) {throw std::system_error(errno, std::generic_category(), "shm_open " + name);}
  if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
    const int error = errno;
    close(fd);
    throw std::system_error(error, std::generic_category(), "acquire listener namespace " + name);
  }
}

RegistryOwner::Lease::~Lease() {close(fd);}

RegistryOwner::RegistryOwner(const WriterOptions & options)
: base_(namespace_base(options)), discovery_name_(base_ + "_discovery"), lease_(base_ + "_lease"),
  instance_(random_instance()), instance_name_(instance_base(base_, instance_)),
  discovery_(recover_discovery(base_, discovery_name_, instance_name_)),
  registry_(SharedMemory::create(instance_name_ + "_registry",
    registry_size(checked_capacity(options.max_frames)))),
  discovery_header_(static_cast<DiscoveryHeader *>(discovery_.writable())),
  header_(new (registry_.writable()) RegistryHeader),
  descriptors_(reinterpret_cast<FrameDescriptor *>(
    static_cast<std::byte *>(registry_.writable()) + sizeof(RegistryHeader))),
  lease_ns_(std::chrono::duration_cast<std::chrono::nanoseconds>(options.liveness_lease).count())
{
  if (lease_ns_ <= 0) {throw std::invalid_argument("liveness lease must be positive");}
  header_->instance = instance_;
  header_->max_frames = options.max_frames;
  for (std::size_t i = 0; i <= options.max_frames; ++i) {new (descriptors_ + i) FrameDescriptor;}
}

RegistryOwner::~RegistryOwner() {stop();}

void RegistryOwner::start() noexcept
{
  heartbeat();
  header_->magic.store(registry_magic, release);
  discovery_header_->state.store(instance_ | online_bit, release);
  notify(discovery_header_->notification);
}

bool RegistryOwner::active() const noexcept
{
  return discovery_header_->state.load(relaxed) == (instance_ | online_bit);
}

void RegistryOwner::begin() noexcept
{
  header_->revision.store(revision_ + 1U, relaxed);
  std::atomic_thread_fence(release);
}

void RegistryOwner::publish(const FrameInfo & frame, std::uint32_t static_slot) noexcept
{
  auto & entry = descriptors_[frame.id];
  if (!entry.version.load(relaxed)) {
    std::memcpy(entry.name, frame.name.c_str(), frame.name.size() + 1);
  }
  if (frame.id <= header_->frame_count.load(relaxed)) {
    header_->last_existing_frame_change.store(revision_ + 2U, relaxed);
  }
  entry.parent.store(frame.parent, relaxed);
  entry.capacity.store(frame.capacity, relaxed);
  entry.is_static.store(frame.is_static ? 1U : 0U, relaxed);
  entry.static_slot.store(static_slot, relaxed);
  entry.version.store(revision_ + 2U, relaxed);
}

void RegistryOwner::commit(std::uint32_t count) noexcept
{
  header_->frame_count.store(count, release);
  revision_ += 2U;
  header_->revision.store(revision_, release);
  notify(header_->notification);
  TF2_SHM_TRACE(graph_committed, instance_name_.c_str(), revision_, count);
}

void RegistryOwner::heartbeat() noexcept
{
  const auto now = monotonic_now_ns();
  const auto previous = header_->alive_until_ns.load(relaxed);
  header_->alive_until_ns.store(now + lease_ns_, release);
  if (previous && previous < now) {notify(discovery_header_->notification);}
}

void RegistryOwner::advance_epoch() noexcept
{
  const auto current = header_->epoch.load(relaxed);
  header_->epoch.store(current + 1U, relaxed);
}

void RegistryOwner::stop() noexcept
{
  if (!active()) {return;}
  discovery_header_->state.store(instance_, release);
  notify(discovery_header_->notification);
  notify(header_->notification);
}

RegistryMapping::RegistryMapping(const std::string & base, std::uint64_t instance, bool prefault)
: mapping(SharedMemory::open(base + "_registry", registry_file_size(base + "_registry"), prefault)),
  header(static_cast<const RegistryHeader *>(mapping.data())),
  descriptors(reinterpret_cast<const FrameDescriptor *>(
    static_cast<const std::byte *>(mapping.data()) + sizeof(RegistryHeader))),
  page_size(system_page_size())
{
  if (header->magic.load(acquire) != registry_magic) {
    throw std::runtime_error("invalid frame registry");
  }
  if (header->abi != registry_abi_version) {throw RegistryAbiError(header->abi);}
  if (header->instance != instance || !header->max_frames || header->max_frames > max_registry_frames ||
    registry_file_size(base + "_registry") != registry_size(header->max_frames))
  {
    throw std::runtime_error("invalid frame registry");
  }
}

const SharedMemory & RegistryMapping::static_page(const std::string & name, bool prefault) const
{
  std::lock_guard lock(static_pages_mutex_);
  const auto found = static_pages_.find(name);
  if (found != static_pages_.end()) {return found->second;}
  return static_pages_.try_emplace(name, SharedMemory::open(name, page_size, prefault)).first->second;
}

WaitStatus wait_for_discovery(const std::string & name, Deadline deadline, int stop_fd,
  int interrupt_fd)
{
  const int fd = inotify_init1(IN_CLOEXEC | IN_NONBLOCK);
  if (fd < 0) {return WaitStatus::error;}
  struct CloseFd {int fd; ~CloseFd() {close(fd);}} scoped{fd};
  if (inotify_add_watch(fd, "/dev/shm", IN_CREATE | IN_MOVED_TO | IN_DELETE_SELF) < 0) {
    return WaitStatus::error;
  }
  const auto path = "/dev/shm" + name;
  alignas(inotify_event) char events[4096];
  for (;;) {
    // Arm the directory watch before checking existence to close the startup race.
    if (access(path.c_str(), F_OK) == 0) {return WaitStatus::changed;}
    const auto remaining = deadline - std::chrono::steady_clock::now();
    if (remaining <= Deadline::duration::zero()) {return WaitStatus::timeout;}
    const auto ms = std::chrono::ceil<std::chrono::milliseconds>(remaining).count();
    struct pollfd watched[] {{fd, POLLIN, 0}, {stop_fd, POLLIN, 0}, {interrupt_fd, POLLIN, 0}};
    const int ready = poll(watched, 3, static_cast<int>(std::min<std::int64_t>(INT_MAX, ms)));
    if (ready < 0 && errno == EINTR) {return WaitStatus::interrupted;}
    if (ready < 0) {return WaitStatus::error;}
    if (ready > 0) {
      if ((watched[1].revents | watched[2].revents) & POLLIN) {return WaitStatus::changed;}
      if (!(watched[0].revents & POLLIN)) {return WaitStatus::error;}
      const auto bytes = read(fd, events, sizeof(events));
      if (bytes < 0 && errno == EINTR) {return WaitStatus::interrupted;}
      if (bytes < 0 && errno != EAGAIN) {return WaitStatus::error;}
    }
  }
}
}  // namespace detail
}  // namespace tf2_shm
