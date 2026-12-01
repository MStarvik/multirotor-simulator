#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Just enough JSON for the MCP server: a value type, a parser and a compact writer.

namespace sim::mcp {

class Json {
 public:
  using Array = std::vector<Json>;
  // Members in the order they were added, which is the order they are written in.
  using Object = std::vector<std::pair<std::string, Json>>;

  Json() = default;  // null
  Json(std::nullptr_t) {}
  Json(bool value) : value_{value} {}
  Json(double value) : value_{value} {}
  Json(int value) : value_{static_cast<double>(value)} {}
  Json(std::size_t value) : value_{static_cast<double>(value)} {}
  Json(std::string value) : value_{std::move(value)} {}
  Json(std::string_view value) : value_{std::string{value}} {}
  Json(const char* value) : value_{std::string{value}} {}
  Json(Array value) : value_{std::make_shared<Array>(std::move(value))} {}
  Json(Object value) : value_{std::make_shared<Object>(std::move(value))} {}

  [[nodiscard]] bool is_null() const { return std::holds_alternative<std::monostate>(value_); }
  [[nodiscard]] bool is_bool() const { return std::holds_alternative<bool>(value_); }
  [[nodiscard]] bool is_number() const { return std::holds_alternative<double>(value_); }
  [[nodiscard]] bool is_string() const { return std::holds_alternative<std::string>(value_); }
  [[nodiscard]] bool is_array() const { return std::holds_alternative<std::shared_ptr<Array>>(value_); }
  [[nodiscard]] bool is_object() const { return std::holds_alternative<std::shared_ptr<Object>>(value_); }

  // Each throws std::bad_variant_access for a value of another type.
  [[nodiscard]] bool as_bool() const { return std::get<bool>(value_); }
  [[nodiscard]] double as_number() const { return std::get<double>(value_); }
  [[nodiscard]] const std::string& as_string() const { return std::get<std::string>(value_); }
  [[nodiscard]] const Array& as_array() const { return *std::get<std::shared_ptr<Array>>(value_); }
  [[nodiscard]] const Object& as_object() const { return *std::get<std::shared_ptr<Object>>(value_); }

  // A member of an object, or nullptr if this isn't an object or has no such member.
  // Parsing keeps only the last of members with the same name.
  [[nodiscard]] const Json* find(std::string_view key) const;

  // Compact, with numbers in their shortest exact form.
  [[nodiscard]] std::string dump() const;

  // Throws std::invalid_argument for malformed JSON.
  [[nodiscard]] static Json parse(std::string_view text);

 private:
  void dump(std::string& out) const;

  // Arrays and objects are shared, so copying a Json is cheap; they are never
  // changed once built.
  std::variant<std::monostate, bool, double, std::string, std::shared_ptr<Array>, std::shared_ptr<Object>> value_;
};

}  // namespace sim::mcp
