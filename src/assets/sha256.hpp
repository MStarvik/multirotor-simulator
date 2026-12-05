#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace sim::assets {

// An asset's name: the SHA-256 of its contents.
using AssetId = std::array<std::uint8_t, 32>;

[[nodiscard]] AssetId sha256(std::span<const std::byte> data);

// As "sha256:" and 64 lowercase hexadecimal digits, which is how files and replies
// name assets.
[[nodiscard]] std::string to_string(const AssetId& id);
// Nothing if the text isn't an asset's name.
[[nodiscard]] std::optional<AssetId> parse_asset_id(std::string_view text);

}  // namespace sim::assets
