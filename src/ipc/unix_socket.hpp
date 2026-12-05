#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <vector>

#include <sys/types.h>
#include <utility>

namespace sim::ipc {

// Owns a file descriptor.
class UniqueFd {
 public:
  UniqueFd() = default;
  explicit UniqueFd(int fd) : fd_{fd} {}
  ~UniqueFd() { reset(); }

  UniqueFd(UniqueFd&& other) noexcept : fd_{std::exchange(other.fd_, -1)} {}
  UniqueFd& operator=(UniqueFd&& other) noexcept {
    if (this != &other) {
      reset(std::exchange(other.fd_, -1));
    }
    return *this;
  }

  [[nodiscard]] int get() const { return fd_; }
  explicit operator bool() const { return fd_ >= 0; }
  void reset(int fd = -1);

 private:
  int fd_ = -1;
};

// A listening SOCK_SEQPACKET UNIX socket. Creates the parent directory (private to
// the user) if needed, and removes the socket file again when destroyed.
class ListeningSocket {
 public:
  // Throws if the path is too long, or if another process is listening on it.
  explicit ListeningSocket(std::filesystem::path path);
  ~ListeningSocket();

  ListeningSocket(const ListeningSocket&) = delete;
  ListeningSocket& operator=(const ListeningSocket&) = delete;

  [[nodiscard]] int fd() const { return fd_.get(); }
  [[nodiscard]] const std::filesystem::path& path() const { return path_; }

  // Accepts a pending connection, or returns an empty UniqueFd if there is none.
  [[nodiscard]] UniqueFd accept() const;

 private:
  std::filesystem::path path_;
  UniqueFd fd_;
};

// Connects to a SOCK_SEQPACKET UNIX socket. Throws std::system_error if nothing
// listens there.
[[nodiscard]] UniqueFd connect_to(const std::filesystem::path& path);

// Sends one message with file descriptors attached (SCM_RIGHTS), without blocking.
// Returns what sendmsg returns, with errno set on failure.
ssize_t send_with_fds(int socket, std::span<const std::byte> message, std::span<const int> fds);

// Receives one message without blocking, and the file descriptors attached to it,
// at most max_received_fds; any more are closed. Returns what recvmsg returns
// (with MSG_TRUNC, the message's whole length), with errno set on failure.
inline constexpr std::size_t max_received_fds = 2;
ssize_t receive_with_fds(int socket, std::span<std::byte> buffer, std::vector<UniqueFd>& fds);

// Waits up to timeout_ms for fd to become readable. Returns poll's revents, or 0 on
// timeout or interruption.
[[nodiscard]] short wait_readable(int fd, int timeout_ms);

}  // namespace sim::ipc
