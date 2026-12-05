#include "files/xml.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <stdexcept>
#include <system_error>

namespace sim::files::xml {
namespace {

bool is_space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

}  // namespace

Document::Document(std::string_view text, const char* root) : text_{text} {
  const pugi::xml_parse_result result = document_.load_buffer(text_.data(), text_.size());
  if (!result) {
    const auto offset = static_cast<std::size_t>(std::max<std::ptrdiff_t>(result.offset, 0));
    const auto line = 1 + std::count(text_.begin(), text_.begin() + static_cast<std::ptrdiff_t>(std::min(offset, text_.size())), '\n');
    throw std::invalid_argument{std::format("line {}: {}", line, result.description())};
  }
  const pugi::xml_node element = this->root();
  if (std::string_view{element.name()} != root) {
    fail(element, std::format("expected <{}>", root));
  }
  if (std::string_view{element.attribute("xmlns").value()} != core_namespace) {
    fail(element, std::format("needs xmlns=\"{}\"", core_namespace));
  }
}

std::size_t Document::line(pugi::xml_node node) const {
  const auto offset = static_cast<std::size_t>(std::max<std::ptrdiff_t>(node.offset_debug(), 0));
  return 1 + static_cast<std::size_t>(
                 std::count(text_.begin(), text_.begin() + static_cast<std::ptrdiff_t>(std::min(offset, text_.size())), '\n'));
}

void Document::fail(pugi::xml_node node, std::string_view what) const {
  throw std::invalid_argument{std::format("line {}: <{}>: {}", line(node), node.name(), what)};
}

std::vector<pugi::xml_node> Document::children(pugi::xml_node node) const {
  std::vector<pugi::xml_node> elements;
  for (const pugi::xml_node child : node.children()) {
    if (child.type() != pugi::node_element) {
      fail(node, "has text in it, which it can't");
    }
    if (std::string_view{child.name()}.contains(':')) {
      fail(child, "no module provides this element's namespace");
    }
    elements.push_back(child);
  }
  return elements;
}

std::optional<std::string_view> Attributes::text(const char* name) {
  read_.emplace_back(name);
  const pugi::xml_attribute attribute = node_.attribute(name);
  if (!attribute) {
    return std::nullopt;
  }
  return std::string_view{attribute.value()};
}

std::string_view Attributes::required_text(const char* name) {
  const auto value = text(name);
  if (!value) {
    fail(std::format("needs a {} attribute", name));
  }
  return *value;
}

std::vector<double> Attributes::numbers(const char* name, std::string_view text) const {
  std::vector<double> values;
  std::size_t i = 0;
  while (true) {
    while (i < text.size() && is_space(text[i])) {
      ++i;
    }
    if (i == text.size()) {
      return values;
    }
    std::size_t end = i;
    while (end < text.size() && !is_space(text[end])) {
      ++end;
    }
    double value = 0.0;
    const auto [parsed_end, error] = std::from_chars(text.data() + i, text.data() + end, value);
    if (error != std::errc{} || parsed_end != text.data() + end || !std::isfinite(value)) {
      fail(std::format("{}=\"{}\" isn't a number", name, text));
    }
    values.push_back(value);
    i = end;
  }
}

std::optional<double> Attributes::number(const char* name) {
  const auto value = text(name);
  if (!value) {
    return std::nullopt;
  }
  const std::vector<double> values = numbers(name, *value);
  if (values.size() != 1) {
    fail(std::format("{} takes one number", name));
  }
  return values.front();
}

double Attributes::required_number(const char* name) {
  const auto value = number(name);
  if (!value) {
    fail(std::format("needs a {} attribute", name));
  }
  return *value;
}

std::optional<std::array<double, 2>> Attributes::vec2(const char* name) {
  const auto value = text(name);
  if (!value) {
    return std::nullopt;
  }
  const std::vector<double> values = numbers(name, *value);
  if (values.size() != 2) {
    fail(std::format("{} takes two numbers", name));
  }
  return std::array{values[0], values[1]};
}

std::optional<Vec3> Attributes::vec3(const char* name) {
  const auto value = text(name);
  if (!value) {
    return std::nullopt;
  }
  const std::vector<double> values = numbers(name, *value);
  if (values.size() != 3) {
    fail(std::format("{} takes three numbers", name));
  }
  return Vec3{values[0], values[1], values[2]};
}

Vec3 Attributes::required_vec3(const char* name) {
  const auto value = vec3(name);
  if (!value) {
    fail(std::format("needs a {} attribute", name));
  }
  return *value;
}

Quat Attributes::rotation(const char* name) {
  const Vec3 angles = vec3(name).value_or(Vec3{});
  return from_euler({.roll = angles.x, .pitch = angles.y, .yaw = angles.z});
}

void Attributes::finish() const {
  for (const pugi::xml_attribute attribute : node_.attributes()) {
    const std::string_view name = attribute.name();
    if (name == "xmlns" || name.starts_with("xmlns:")) {
      continue;
    }
    if (std::ranges::find(read_, name) == read_.end()) {
      fail(std::format("has no attribute {}", name));
    }
  }
}

std::string format_number(double value) {
  const std::string text = std::format("{:.9g}", value);
  return text == "-0" ? "0" : text;
}

std::string format_vec3(const Vec3& v) {
  return std::format("{} {} {}", format_number(v.x), format_number(v.y), format_number(v.z));
}

}  // namespace sim::files::xml
