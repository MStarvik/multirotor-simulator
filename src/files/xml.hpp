#pragma once

// Reading the XML of vehicle and scene files strictly: every attribute and element
// must be one the reader knows, so that typos are errors rather than silently
// ignored. Errors name the line, the element and what is wrong with it.

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <pugixml.hpp>

#include "sim/math.hpp"

namespace sim::files::xml {

// The namespace of the simulator's own elements.
inline constexpr std::string_view core_namespace = "urn:multirotor-sim:1";

class Document {
 public:
  // Throws std::invalid_argument if the text isn't well-formed XML, or its root isn't
  // the element `root` in the core namespace.
  Document(std::string_view text, const char* root);

  [[nodiscard]] pugi::xml_node root() const { return document_.document_element(); }

  // Throws std::invalid_argument saying where `node` is and what is wrong with it.
  [[noreturn]] void fail(pugi::xml_node node, std::string_view what) const;

  // The element children of `node`, refusing text and elements from other
  // namespaces, which no module provides yet.
  [[nodiscard]] std::vector<pugi::xml_node> children(pugi::xml_node node) const;

 private:
  [[nodiscard]] std::size_t line(pugi::xml_node node) const;

  std::string text_;
  pugi::xml_document document_;
};

// Reads one element's attributes. finish() refuses any that weren't read.
class Attributes {
 public:
  Attributes(const Document& document, pugi::xml_node node) : document_{document}, node_{node} {}

  [[nodiscard]] std::optional<std::string_view> text(const char* name);
  [[nodiscard]] std::string_view required_text(const char* name);
  [[nodiscard]] std::optional<double> number(const char* name);
  [[nodiscard]] double required_number(const char* name);
  [[nodiscard]] std::optional<std::array<double, 2>> vec2(const char* name);
  [[nodiscard]] std::optional<Vec3> vec3(const char* name);
  [[nodiscard]] Vec3 required_vec3(const char* name);

  // Z-Y-X Euler angles "roll pitch yaw", rad.
  [[nodiscard]] Quat rotation(const char* name);

  void finish() const;

  [[noreturn]] void fail(std::string_view what) const { document_.fail(node_, what); }

 private:
  [[nodiscard]] std::vector<double> numbers(const char* name, std::string_view text) const;

  const Document& document_;
  pugi::xml_node node_;
  std::vector<std::string> read_;
};

// Rounded to 9 significant digits, which is plenty for a vehicle or a scene and
// keeps files readable.
[[nodiscard]] std::string format_number(double value);
[[nodiscard]] std::string format_vec3(const Vec3& v);

}  // namespace sim::files::xml
