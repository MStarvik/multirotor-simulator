#pragma once

// The simulator's assets: visual meshes it passes on to viewers without parsing
// them, each in a sealed memfd named by the SHA-256 of its contents.

#include <cstddef>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

#include "assets/sha256.hpp"
#include "ipc/unix_socket.hpp"

namespace sim::ipc {

inline constexpr std::size_t max_asset_size = std::size_t{64} << 20;

class AssetStore {
 public:
  // Thread safe. Throw std::invalid_argument for an asset larger than
  // max_asset_size, or a memfd that isn't sealed against writing and resizing, and
  // std::system_error if it can't be stored. Adding what is already there returns
  // its name.
  assets::AssetId add(std::span<const std::byte> contents);
  assets::AssetId add(UniqueFd memfd);

  // Thread safe. The asset's memfd, which stays open as long as the store, and its
  // size; nothing if there is no such asset.
  struct Stored {
    int fd;
    std::size_t size;
  };
  [[nodiscard]] std::optional<Stored> find(const assets::AssetId& id) const;
  // Its contents, for a reader in this process.
  [[nodiscard]] std::optional<std::vector<std::byte>> read(const assets::AssetId& id) const;

 private:
  struct Asset {
    UniqueFd fd;
    std::size_t size;
  };

  mutable std::mutex mutex_;
  std::map<assets::AssetId, Asset> assets_;  // Guarded by mutex_.
};

}  // namespace sim::ipc
