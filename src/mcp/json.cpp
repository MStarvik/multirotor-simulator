#include "mcp/json.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <format>
#include <stdexcept>

namespace sim::mcp {
namespace {

constexpr int max_depth = 64;

class Parser {
 public:
  explicit Parser(std::string_view text) : text_{text} {}

  Json parse_document() {
    Json value = parse_value(0);
    skip_space();
    if (position_ != text_.size()) {
      fail("unexpected text after the value");
    }
    return value;
  }

 private:
  [[noreturn]] void fail(std::string_view what) const {
    throw std::invalid_argument{std::format("invalid JSON at offset {}: {}", position_, what)};
  }

  void skip_space() {
    while (position_ < text_.size() &&
           (text_[position_] == ' ' || text_[position_] == '\t' || text_[position_] == '\n' ||
            text_[position_] == '\r')) {
      ++position_;
    }
  }

  [[nodiscard]] char peek() const { return position_ < text_.size() ? text_[position_] : '\0'; }

  void expect(char c) {
    if (peek() != c) {
      fail(std::format("expected '{}'", c));
    }
    ++position_;
  }

  bool consume(std::string_view word) {
    if (text_.substr(position_).starts_with(word)) {
      position_ += word.size();
      return true;
    }
    return false;
  }

  Json parse_value(int depth) {
    if (depth > max_depth) {
      fail("nested too deeply");
    }
    skip_space();
    switch (peek()) {
      case '{': return parse_object(depth);
      case '[': return parse_array(depth);
      case '"': return parse_string();
      case 't':
        if (consume("true")) {
          return true;
        }
        break;
      case 'f':
        if (consume("false")) {
          return false;
        }
        break;
      case 'n':
        if (consume("null")) {
          return nullptr;
        }
        break;
      default:
        if (peek() == '-' || (peek() >= '0' && peek() <= '9')) {
          return parse_number();
        }
        break;
    }
    fail("expected a value");
  }

  Json parse_object(int depth) {
    expect('{');
    Json::Object object;
    skip_space();
    if (peek() == '}') {
      ++position_;
      return object;
    }
    while (true) {
      skip_space();
      if (peek() != '"') {
        fail("expected a member name");
      }
      std::string key = parse_string().as_string();
      skip_space();
      expect(':');
      Json value = parse_value(depth + 1);
      const auto existing = std::ranges::find(object, key, &std::pair<std::string, Json>::first);
      if (existing != object.end()) {
        existing->second = std::move(value);
      } else {
        object.emplace_back(std::move(key), std::move(value));
      }
      skip_space();
      if (peek() == ',') {
        ++position_;
        continue;
      }
      expect('}');
      return object;
    }
  }

  Json parse_array(int depth) {
    expect('[');
    Json::Array array;
    skip_space();
    if (peek() == ']') {
      ++position_;
      return array;
    }
    while (true) {
      array.push_back(parse_value(depth + 1));
      skip_space();
      if (peek() == ',') {
        ++position_;
        continue;
      }
      expect(']');
      return array;
    }
  }

  Json parse_number() {
    // JSON's grammar is stricter than from_chars': no leading '+', no leading zeros,
    // digits on both sides of the point.
    const std::size_t start = position_;
    const auto digits = [&] {
      const std::size_t first = position_;
      while (peek() >= '0' && peek() <= '9') {
        ++position_;
      }
      if (position_ == first) {
        fail("expected a digit");
      }
    };
    if (peek() == '-') {
      ++position_;
    }
    if (peek() == '0') {
      ++position_;
    } else {
      digits();
    }
    if (peek() == '.') {
      ++position_;
      digits();
    }
    if (peek() == 'e' || peek() == 'E') {
      ++position_;
      if (peek() == '+' || peek() == '-') {
        ++position_;
      }
      digits();
    }
    double value = 0.0;
    const std::string_view number = text_.substr(start, position_ - start);
    const auto [end, error] = std::from_chars(number.data(), number.data() + number.size(), value);
    if (error != std::errc{} || end != number.data() + number.size()) {
      fail("a number out of range");
    }
    return value;
  }

  std::uint32_t parse_hex4() {
    if (position_ + 4 > text_.size()) {
      fail("a truncated \\u escape");
    }
    std::uint32_t value = 0;
    const auto [end, error] = std::from_chars(text_.data() + position_, text_.data() + position_ + 4, value, 16);
    if (error != std::errc{} || end != text_.data() + position_ + 4) {
      fail("an invalid \\u escape");
    }
    position_ += 4;
    return value;
  }

  static void append_utf8(std::string& out, std::uint32_t code_point) {
    const auto byte = [&](std::uint32_t b) { out.push_back(static_cast<char>(b)); };
    if (code_point < 0x80) {
      byte(code_point);
    } else if (code_point < 0x800) {
      byte(0xC0 | (code_point >> 6));
      byte(0x80 | (code_point & 0x3F));
    } else if (code_point < 0x10000) {
      byte(0xE0 | (code_point >> 12));
      byte(0x80 | ((code_point >> 6) & 0x3F));
      byte(0x80 | (code_point & 0x3F));
    } else {
      byte(0xF0 | (code_point >> 18));
      byte(0x80 | ((code_point >> 12) & 0x3F));
      byte(0x80 | ((code_point >> 6) & 0x3F));
      byte(0x80 | (code_point & 0x3F));
    }
  }

  Json parse_string() {
    expect('"');
    std::string out;
    while (true) {
      if (position_ >= text_.size()) {
        fail("an unterminated string");
      }
      const char c = text_[position_++];
      if (c == '"') {
        return out;
      }
      if (static_cast<unsigned char>(c) < 0x20) {
        fail("a control character in a string");
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (position_ >= text_.size()) {
        fail("an unterminated string");
      }
      switch (const char escape = text_[position_++]) {
        case '"': out.push_back('"'); break;
        case '\\': out.push_back('\\'); break;
        case '/': out.push_back('/'); break;
        case 'b': out.push_back('\b'); break;
        case 'f': out.push_back('\f'); break;
        case 'n': out.push_back('\n'); break;
        case 'r': out.push_back('\r'); break;
        case 't': out.push_back('\t'); break;
        case 'u': {
          std::uint32_t code_point = parse_hex4();
          if (code_point >= 0xD800 && code_point < 0xDC00) {
            // A high surrogate, which must be followed by a low one.
            if (!consume("\\u")) {
              fail("an unpaired surrogate");
            }
            const std::uint32_t low = parse_hex4();
            if (low < 0xDC00 || low >= 0xE000) {
              fail("an unpaired surrogate");
            }
            code_point = 0x10000 + ((code_point - 0xD800) << 10) + (low - 0xDC00);
          } else if (code_point >= 0xDC00 && code_point < 0xE000) {
            fail("an unpaired surrogate");
          }
          append_utf8(out, code_point);
          break;
        }
        default:
          fail(std::format("an invalid escape '\\{}'", escape));
      }
    }
  }

  std::string_view text_;
  std::size_t position_ = 0;
};

void dump_string(std::string& out, std::string_view text) {
  out.push_back('"');
  for (const char c : text) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          out += std::format("\\u{:04x}", static_cast<unsigned>(c));
        } else {
          out.push_back(c);
        }
        break;
    }
  }
  out.push_back('"');
}

}  // namespace

const Json* Json::find(std::string_view key) const {
  if (!is_object()) {
    return nullptr;
  }
  const Object& object = as_object();
  const auto member = std::ranges::find(object, key, &std::pair<std::string, Json>::first);
  return member != object.end() ? &member->second : nullptr;
}

std::string Json::dump() const {
  std::string out;
  dump(out);
  return out;
}

void Json::dump(std::string& out) const {
  if (is_null()) {
    out += "null";
  } else if (is_bool()) {
    out += as_bool() ? "true" : "false";
  } else if (is_number()) {
    const double number = as_number();
    if (!std::isfinite(number)) {
      out += "null";  // JSON has no infinities or NaN.
    } else if (number == std::trunc(number) && std::abs(number) < 1e15) {
      out += std::format("{}", static_cast<long long>(number));  // No "-0" or exponent.
    } else {
      out += std::format("{}", number);
    }
  } else if (is_string()) {
    dump_string(out, as_string());
  } else if (is_array()) {
    out.push_back('[');
    bool first = true;
    for (const Json& element : as_array()) {
      if (!std::exchange(first, false)) {
        out.push_back(',');
      }
      element.dump(out);
    }
    out.push_back(']');
  } else {
    out.push_back('{');
    bool first = true;
    for (const auto& [key, value] : as_object()) {
      if (!std::exchange(first, false)) {
        out.push_back(',');
      }
      dump_string(out, key);
      out.push_back(':');
      value.dump(out);
    }
    out.push_back('}');
  }
}

Json Json::parse(std::string_view text) { return Parser{text}.parse_document(); }

}  // namespace sim::mcp
