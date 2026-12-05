// Checks asset names (SHA-256) and reading and writing visual meshes (.glb).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <format>
#include <print>
#include <source_location>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "assets/glb.hpp"
#include "assets/sha256.hpp"
#include "assets/shapes.hpp"

namespace {

using namespace sim::assets;

int failures = 0;

void check(bool condition, const char* what, std::source_location where = std::source_location::current()) {
  if (!condition) {
    std::println(stderr, "{}:{}: check failed: {}", where.file_name(), where.line(), what);
    ++failures;
  }
}

std::string hash_of(std::string_view text) { return to_string(sha256(std::as_bytes(std::span{text}))); }

void test_sha256() {
  check(hash_of("") == "sha256:e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "the empty string");
  check(hash_of("abc") == "sha256:ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "abc");
  // 56 bytes: the length no longer fits in the last block.
  check(hash_of("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
            "sha256:248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
        "two blocks of padding");
  const std::string million(1'000'000, 'a');
  check(hash_of(million) == "sha256:cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
        "a million a's");

  const AssetId id = sha256(std::as_bytes(std::span{std::string_view{"abc"}}));
  check(parse_asset_id(to_string(id)) == id, "a name reads back");
  check(!parse_asset_id("sha256:xyz") && !parse_asset_id("md5:00") && !parse_asset_id(to_string(id) + "0"),
        "other text isn't a name");
}

bool near(const std::array<float, 3>& a, const std::array<float, 3>& b) {
  return std::abs(a[0] - b[0]) < 1e-6f && std::abs(a[1] - b[1]) < 1e-6f && std::abs(a[2] - b[2]) < 1e-6f;
}

void test_round_trip() {
  const sim::render::Mesh vehicle = make_multirotor_mesh(sim::make_multirotor({}));
  const std::vector<std::byte> glb = write_glb(vehicle);
  check(write_glb(vehicle) == glb, "the same mesh gives the same bytes");
  const sim::render::Mesh read = read_glb(glb);
  bool same = read.vertices.size() == vehicle.vertices.size();
  for (std::size_t i = 0; same && i < read.vertices.size(); ++i) {
    same = near(read.vertices[i].position, vehicle.vertices[i].position) &&
           near(read.vertices[i].normal, vehicle.vertices[i].normal) &&
           near(read.vertices[i].color, vehicle.vertices[i].color);
  }
  check(same, "a written mesh reads back as it was");
  check(read_glb(write_glb({})).vertices.empty(), "an empty mesh reads back empty");
}

template <typename T>
void append(std::vector<std::byte>& out, const T& value) {
  const auto bytes = std::as_bytes(std::span{&value, 1});
  out.insert(out.end(), bytes.begin(), bytes.end());
}

// A .glb as another tool might write it: one triangle by index, in a node moved
// one meter along glTF's +X (left) and a child node, with a red material.
std::vector<std::byte> foreign_glb(std::string_view buffer_uri = {}) {
  std::vector<std::byte> binary;
  for (const float v : {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f}) {
    append(binary, v);
  }
  for (const std::uint16_t i : {std::uint16_t{0}, std::uint16_t{1}, std::uint16_t{2}, std::uint16_t{0}}) {
    append(binary, i);  // The fourth only pads to four bytes.
  }
  const std::string uri = buffer_uri.empty() ? "" : std::format(R"("uri":"{}",)", buffer_uri);
  std::string json = std::format(
      R"({{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],)"
      R"("nodes":[{{"translation":[1,0,0],"children":[1]}},{{"mesh":0}}],)"
      R"("meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}},"indices":1,"material":0}}]}}],)"
      R"("materials":[{{"pbrMetallicRoughness":{{"baseColorFactor":[1,0,0,1]}}}}],)"
      R"("buffers":[{{{}"byteLength":{}}}],)"
      R"("bufferViews":[{{"buffer":0,"byteLength":36}},{{"buffer":0,"byteOffset":36,"byteLength":6}}],)"
      R"("accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[0,1,1]}},)"
      R"({{"bufferView":1,"componentType":5123,"count":3,"type":"SCALAR"}}]}})",
      uri, binary.size());
  while (json.size() % 4 != 0) {
    json += ' ';
  }
  std::vector<std::byte> glb;
  append(glb, std::uint32_t{0x46546C67});
  append(glb, std::uint32_t{2});
  append(glb, static_cast<std::uint32_t>(12 + 8 + json.size() + 8 + binary.size()));
  append(glb, static_cast<std::uint32_t>(json.size()));
  append(glb, std::uint32_t{0x4E4F534A});
  for (const char c : json) {
    glb.push_back(static_cast<std::byte>(c));
  }
  append(glb, static_cast<std::uint32_t>(binary.size()));
  append(glb, std::uint32_t{0x004E4942});
  glb.insert(glb.end(), binary.begin(), binary.end());
  return glb;
}

void test_foreign_glb() {
  const sim::render::Mesh mesh = read_glb(foreign_glb());
  check(mesh.vertices.size() == 3, "indexed triangles are expanded");
  if (mesh.vertices.size() == 3) {
    // glTF +X is left, +Y up, +Z forward: FRD (forward, right, down).
    check(near(mesh.vertices[0].position, {0.0f, -1.0f, 0.0f}), "node transforms apply, and left is -y");
    check(near(mesh.vertices[1].position, {1.0f, -1.0f, 0.0f}), "glTF's +Z is forward");
    check(near(mesh.vertices[2].position, {0.0f, -1.0f, -1.0f}), "glTF's +Y is up, which is -z");
    check(near(mesh.vertices[0].color, {1.0f, 0.0f, 0.0f}), "the material's base color applies");
    const auto& n = mesh.vertices[0].normal;
    check(std::abs(std::abs(n[1]) - 1.0f) < 1e-6f, "a mesh without normals is shaded flat");
  }

  const auto refused = [](std::vector<std::byte> glb) {
    try {
      (void)read_glb(glb);
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  };
  check(refused(foreign_glb("/etc/passwd")), "a buffer outside the .glb is refused");
  std::vector<std::byte> truncated = foreign_glb();
  truncated.resize(truncated.size() - 8);
  check(refused(truncated), "a truncated .glb is refused");
  check(refused(std::vector<std::byte>(100, std::byte{0x41})), "something else is refused");
}

}  // namespace

int main() {
  test_sha256();
  test_round_trip();
  test_foreign_glb();
  if (failures == 0) {
    std::println("All asset checks passed");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
