#include "ipc/asset_store.hpp"

#include <cerrno>
#include <stdexcept>
#include <system_error>
#include <utility>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace sim::ipc {
namespace {

constexpr int immutable = F_SEAL_WRITE | F_SEAL_SHRINK | F_SEAL_GROW;

[[noreturn]] void throw_errno(const char* what) { throw std::system_error{errno, std::generic_category(), what}; }

}  // namespace

assets::AssetId AssetStore::add(std::span<const std::byte> contents) {
  if (contents.size() > max_asset_size) {
    throw std::invalid_argument{"an asset larger than 64 MiB"};
  }
  UniqueFd fd{::memfd_create("multirotor-sim-asset", MFD_CLOEXEC | MFD_ALLOW_SEALING)};
  if (!fd) {
    throw_errno("memfd_create");
  }
  for (std::size_t written = 0; written < contents.size();) {
    const ssize_t n = ::write(fd.get(), contents.data() + written, contents.size() - written);
    if (n < 0 && errno != EINTR) {
      throw_errno("writing an asset");
    }
    written += n > 0 ? static_cast<std::size_t>(n) : 0;
  }
  if (::fcntl(fd.get(), F_ADD_SEALS, immutable | F_SEAL_SEAL) != 0) {
    throw_errno("sealing an asset");
  }
  return add(std::move(fd));
}

assets::AssetId AssetStore::add(UniqueFd memfd) {
  // Sealed, so that it can't change underneath its name, or shrink underneath a
  // reader's mapping.
  const int seals = ::fcntl(memfd.get(), F_GET_SEALS);
  if (seals < 0 || (seals & immutable) != immutable) {
    throw std::invalid_argument{"an asset must be a memfd sealed against writing, shrinking and growing"};
  }
  struct stat status{};
  if (::fstat(memfd.get(), &status) != 0) {
    throw_errno("fstat");
  }
  const auto size = static_cast<std::size_t>(status.st_size);
  if (size > max_asset_size) {
    throw std::invalid_argument{"an asset larger than 64 MiB"};
  }

  assets::AssetId id{};
  if (size == 0) {
    id = assets::sha256({});
  } else {
    void* data = ::mmap(nullptr, size, PROT_READ, MAP_SHARED, memfd.get(), 0);
    if (data == MAP_FAILED) {
      throw_errno("mmap");
    }
    id = assets::sha256({static_cast<const std::byte*>(data), size});
    ::munmap(data, size);
  }

  const std::lock_guard lock{mutex_};
  assets_.try_emplace(id, Asset{.fd = std::move(memfd), .size = size});
  return id;
}

std::optional<AssetStore::Stored> AssetStore::find(const assets::AssetId& id) const {
  const std::lock_guard lock{mutex_};
  const auto found = assets_.find(id);
  if (found == assets_.end()) {
    return std::nullopt;
  }
  return Stored{.fd = found->second.fd.get(), .size = found->second.size};
}

std::optional<std::vector<std::byte>> AssetStore::read(const assets::AssetId& id) const {
  const std::optional<Stored> stored = find(id);
  if (!stored) {
    return std::nullopt;
  }
  std::vector<std::byte> contents(stored->size);
  for (std::size_t done = 0; done < contents.size();) {
    const ssize_t n = ::pread(stored->fd, contents.data() + done, contents.size() - done, static_cast<off_t>(done));
    if (n <= 0) {
      if (n < 0 && errno == EINTR) {
        continue;
      }
      throw_errno("reading an asset");
    }
    done += static_cast<std::size_t>(n);
  }
  return contents;
}

}  // namespace sim::ipc
