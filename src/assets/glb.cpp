#include "assets/glb.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#define CGLTF_IMPLEMENTATION
#include <cgltf.h>

namespace sim::assets {
namespace {

static_assert(std::endian::native == std::endian::little, "glTF is little-endian");

using Float3 = std::array<float, 3>;

// glTF (left, up, forward) from FRD (forward, right, down), and back.
Float3 to_gltf(const Float3& v) { return {-v[1], -v[2], v[0]}; }
Float3 from_gltf(const Float3& v) { return {v[2], -v[0], -v[1]}; }

template <typename T>
void append(std::vector<std::byte>& out, const T& value) {
  const auto bytes = std::as_bytes(std::span{&value, 1});
  out.insert(out.end(), bytes.begin(), bytes.end());
}

void pad(std::vector<std::byte>& out, std::byte with) {
  while (out.size() % 4 != 0) {
    out.push_back(with);
  }
}

std::string json_vec3(const Float3& v) { return std::format("[{},{},{}]", v[0], v[1], v[2]); }

}  // namespace

std::vector<std::byte> write_glb(const render::Mesh& mesh) {
  const std::size_t count = mesh.vertices.size();
  std::vector<std::byte> binary;
  Float3 min{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
  Float3 max{-min[0], -min[1], -min[2]};
  for (const render::Vertex& vertex : mesh.vertices) {
    const Float3 position = to_gltf(vertex.position);
    append(binary, position);
    for (std::size_t i = 0; i < 3; ++i) {
      min[i] = std::min(min[i], position[i]);
      max[i] = std::max(max[i], position[i]);
    }
  }
  for (const render::Vertex& vertex : mesh.vertices) {
    append(binary, to_gltf(vertex.normal));
  }
  for (const render::Vertex& vertex : mesh.vertices) {
    append(binary, vertex.color);
  }

  // glTF doesn't allow an accessor of no vertices, so an empty mesh is a scene
  // without nodes.
  const std::size_t stride = count * sizeof(Float3);
  std::string json;
  if (count == 0) {
    json = R"({"asset":{"version":"2.0","generator":"multirotor-sim"},"scene":0,"scenes":[{"nodes":[]}]})";
  } else {
    json = std::format(
        R"({{"asset":{{"version":"2.0","generator":"multirotor-sim"}},"scene":0,"scenes":[{{"nodes":[0]}}],)"
        R"("nodes":[{{"mesh":0}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1,"COLOR_0":2}},"mode":4}}]}}],)"
        R"("buffers":[{{"byteLength":{0}}}],"bufferViews":[)"
        R"({{"buffer":0,"byteOffset":0,"byteLength":{1},"target":34962}},)"
        R"({{"buffer":0,"byteOffset":{1},"byteLength":{1},"target":34962}},)"
        R"({{"buffer":0,"byteOffset":{2},"byteLength":{1},"target":34962}}],"accessors":[)"
        R"({{"bufferView":0,"componentType":5126,"count":{3},"type":"VEC3","min":{4},"max":{5}}},)"
        R"({{"bufferView":1,"componentType":5126,"count":{3},"type":"VEC3"}},)"
        R"({{"bufferView":2,"componentType":5126,"count":{3},"type":"VEC3"}}]}})",
        binary.size(), stride, 2 * stride, count, json_vec3(min), json_vec3(max));
  }

  std::vector<std::byte> json_chunk(reinterpret_cast<const std::byte*>(json.data()),
                                    reinterpret_cast<const std::byte*>(json.data() + json.size()));
  pad(json_chunk, std::byte{' '});
  pad(binary, std::byte{0});

  std::vector<std::byte> out;
  const std::size_t total = 12 + 8 + json_chunk.size() + (count == 0 ? 0 : 8 + binary.size());
  append(out, std::uint32_t{0x46546C67});  // "glTF"
  append(out, std::uint32_t{2});
  append(out, static_cast<std::uint32_t>(total));
  append(out, static_cast<std::uint32_t>(json_chunk.size()));
  append(out, std::uint32_t{0x4E4F534A});  // "JSON"
  out.insert(out.end(), json_chunk.begin(), json_chunk.end());
  if (count != 0) {
    append(out, static_cast<std::uint32_t>(binary.size()));
    append(out, std::uint32_t{0x004E4942});  // "BIN"
    out.insert(out.end(), binary.begin(), binary.end());
  }
  return out;
}

namespace {

struct Data {
  cgltf_data* data = nullptr;
  ~Data() { cgltf_free(data); }
};

// Column-major 4x4, as glTF stores it.
Float3 transform_point(const float (&m)[16], const Float3& p) {
  return {m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12], m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
          m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]};
}

// By the cofactors of the upper 3x3, which is the inverse transpose up to a
// scale, so it is right for any transform once normalized.
Float3 transform_normal(const float (&m)[16], const Float3& n) {
  const auto a = [&](int row, int column) { return m[column * 4 + row]; };
  const float c00 = a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1);
  const float c01 = a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2);
  const float c02 = a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0);
  const float c10 = a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2);
  const float c11 = a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0);
  const float c12 = a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1);
  const float c20 = a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1);
  const float c21 = a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2);
  const float c22 = a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0);
  const Float3 r{c00 * n[0] + c01 * n[1] + c02 * n[2], c10 * n[0] + c11 * n[1] + c12 * n[2],
                 c20 * n[0] + c21 * n[1] + c22 * n[2]};
  const float length = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
  return length > 0.0f ? Float3{r[0] / length, r[1] / length, r[2] / length} : Float3{0.0f, 0.0f, 1.0f};
}

Float3 face_normal(const Float3& a, const Float3& b, const Float3& c) {
  const Float3 u{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
  const Float3 v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
  const Float3 n{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
  const float length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  return length > 0.0f ? Float3{n[0] / length, n[1] / length, n[2] / length} : Float3{0.0f, 1.0f, 0.0f};
}

void add_primitive(render::Mesh& mesh, const cgltf_primitive& primitive, const float (&world)[16]) {
  if (primitive.type != cgltf_primitive_type_triangles) {
    return;  // Points and lines have no surface to draw.
  }
  const cgltf_accessor* positions = nullptr;
  const cgltf_accessor* normals = nullptr;
  const cgltf_accessor* colors = nullptr;
  for (cgltf_size i = 0; i < primitive.attributes_count; ++i) {
    const cgltf_attribute& attribute = primitive.attributes[i];
    if (attribute.type == cgltf_attribute_type_position) {
      positions = attribute.data;
    } else if (attribute.type == cgltf_attribute_type_normal) {
      normals = attribute.data;
    } else if (attribute.type == cgltf_attribute_type_color && attribute.index == 0) {
      colors = attribute.data;
    }
  }
  if (positions == nullptr) {
    return;
  }
  Float3 base{1.0f, 1.0f, 1.0f};
  if (primitive.material != nullptr && primitive.material->has_pbr_metallic_roughness) {
    const cgltf_float* factor = primitive.material->pbr_metallic_roughness.base_color_factor;
    base = {factor[0], factor[1], factor[2]};
  }

  const cgltf_size count = primitive.indices != nullptr ? primitive.indices->count : positions->count;
  if (count / 3 * 3 > max_glb_vertices - mesh.vertices.size()) {
    throw std::invalid_argument{"a .glb with too many vertices"};
  }
  const auto vertex = [&](cgltf_size i) -> render::Vertex {
    const cgltf_size index = primitive.indices != nullptr ? cgltf_accessor_read_index(primitive.indices, i) : i;
    if (index >= positions->count) {
      throw std::invalid_argument{"a .glb with an index past its vertices"};
    }
    render::Vertex v{.position = {}, .normal = {0.0f, 0.0f, 0.0f}, .color = base};
    cgltf_accessor_read_float(positions, index, v.position.data(), 3);
    v.position = from_gltf(transform_point(world, v.position));
    if (normals != nullptr && index < normals->count) {
      Float3 normal{};
      cgltf_accessor_read_float(normals, index, normal.data(), 3);
      v.normal = from_gltf(transform_normal(world, normal));
    }
    if (colors != nullptr && index < colors->count) {
      std::array<float, 4> color{1.0f, 1.0f, 1.0f, 1.0f};
      cgltf_accessor_read_float(colors, index, color.data(), cgltf_num_components(colors->type));
      v.color = {base[0] * color[0], base[1] * color[1], base[2] * color[2]};
    }
    return v;
  };
  for (cgltf_size i = 0; i + 2 < count; i += 3) {
    std::array<render::Vertex, 3> triangle{vertex(i), vertex(i + 1), vertex(i + 2)};
    if (normals == nullptr) {
      // Flat shading. The winding is in glTF's frame, which converting preserves.
      const Float3 n = face_normal(triangle[0].position, triangle[1].position, triangle[2].position);
      for (render::Vertex& v : triangle) {
        v.normal = n;
      }
    }
    mesh.vertices.insert(mesh.vertices.end(), triangle.begin(), triangle.end());
  }
}

void add_node(render::Mesh& mesh, const cgltf_node& node, int depth) {
  if (depth > 64) {
    throw std::invalid_argument{"a .glb whose nodes nest too deeply"};
  }
  if (node.mesh != nullptr) {
    float world[16];
    cgltf_node_transform_world(&node, world);
    for (cgltf_size i = 0; i < node.mesh->primitives_count; ++i) {
      add_primitive(mesh, node.mesh->primitives[i], world);
    }
  }
  for (cgltf_size i = 0; i < node.children_count; ++i) {
    add_node(mesh, *node.children[i], depth + 1);
  }
}

}  // namespace

render::Mesh read_glb(std::span<const std::byte> glb) {
  cgltf_options options{};
  options.type = cgltf_file_type_glb;
  Data parsed;
  if (cgltf_parse(&options, glb.data(), glb.size(), &parsed.data) != cgltf_result_success) {
    throw std::invalid_argument{"not a valid .glb"};
  }
  // Only the .glb's own binary chunk: a buffer elsewhere would mean reading files or
  // URIs the asset names.
  for (cgltf_size i = 0; i < parsed.data->buffers_count; ++i) {
    if (parsed.data->buffers[i].uri != nullptr || i > 0) {
      throw std::invalid_argument{"a .glb with buffers outside it"};
    }
  }
  if (cgltf_load_buffers(&options, parsed.data, nullptr) != cgltf_result_success ||
      cgltf_validate(parsed.data) != cgltf_result_success) {
    throw std::invalid_argument{"not a valid .glb"};
  }

  render::Mesh mesh;
  const cgltf_data& data = *parsed.data;
  if (const cgltf_scene* scene = data.scene != nullptr ? data.scene : nullptr; scene != nullptr) {
    for (cgltf_size i = 0; i < scene->nodes_count; ++i) {
      add_node(mesh, *scene->nodes[i], 0);
    }
  } else {
    for (cgltf_size i = 0; i < data.nodes_count; ++i) {
      if (data.nodes[i].parent == nullptr) {
        add_node(mesh, data.nodes[i], 0);
      }
    }
  }
  return mesh;
}

}  // namespace sim::assets
