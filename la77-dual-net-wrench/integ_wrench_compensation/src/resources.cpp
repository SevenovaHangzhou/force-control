#include "integ_wrench_compensation/detail/resources.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace integ_wrench_compensation
{
namespace detail
{
namespace
{

[[noreturn]] void fail(const std::string & message)
{
  throw std::runtime_error(message);
}

bool is_space(char c)
{
  return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
}

// 与区域设置无关的十进制解析；必须吃完整个片段且结果有限。
bool parse_double(const char * first, const char * last, double & value)
{
  if (first != last && *first == '+') {
    ++first;
  }
  if (first == last) {
    return false;
  }
  const auto result = std::from_chars(first, last, value);
  return result.ec == std::errc() && result.ptr == last && std::isfinite(value);
}

Vector3 parse_vector3(const std::string & text, const std::string & what)
{
  Vector3 out{};
  std::size_t count = 0;
  std::size_t position = 0;
  while (position < text.size()) {
    while (position < text.size() && is_space(text[position])) {
      ++position;
    }
    if (position == text.size()) {
      break;
    }
    std::size_t end = position;
    while (end < text.size() && !is_space(text[end])) {
      ++end;
    }
    double value = 0.0;
    if (count == 3 || !parse_double(text.data() + position, text.data() + end, value)) {
      fail("bad URDF vector in " + what + ": '" + text + "'");
    }
    out[count++] = value;
    position = end;
  }
  if (count != 3) {
    fail("bad URDF vector in " + what + ": '" + text + "'");
  }
  return out;
}

Matrix3 multiply(const Matrix3 & a, const Matrix3 & b)
{
  Matrix3 out{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      out[row * 3 + column] = a[row * 3] * b[column] + a[row * 3 + 1] * b[3 + column] +
        a[row * 3 + 2] * b[6 + column];
    }
  }
  return out;
}

Matrix3 transpose(const Matrix3 & a)
{
  return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}

Vector3 rotate(const Matrix3 & a, const Vector3 & v)
{
  return {a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2],
    a[6] * v[0] + a[7] * v[1] + a[8] * v[2]};
}

constexpr Matrix3 kIdentity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

// URDF 的 rpy 是绕固定轴 X、Y、Z 依次转动：R = Rz(yaw) Ry(pitch) Rx(roll)。
Matrix3 rpy_matrix(const Vector3 & rpy)
{
  const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]);
  const double cp = std::cos(rpy[1]), sp = std::sin(rpy[1]);
  const double cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
  return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr};
}

// ---- SHA-256 (FIPS 180-4) ----------------------------------------------

constexpr std::array<std::uint32_t, 64> kRound{
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

std::uint32_t rotate_right(std::uint32_t value, unsigned bits)
{
  return (value >> bits) | (value << (32U - bits));
}

void sha256_block(std::array<std::uint32_t, 8> & state, const unsigned char * block)
{
  std::array<std::uint32_t, 64> w{};
  for (std::size_t i = 0; i < 16; ++i) {
    w[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24) |
      (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16) |
      (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8) |
      static_cast<std::uint32_t>(block[i * 4 + 3]);
  }
  for (std::size_t i = 16; i < 64; ++i) {
    const std::uint32_t s0 = rotate_right(w[i - 15], 7) ^ rotate_right(w[i - 15], 18) ^ (w[i - 15] >> 3);
    const std::uint32_t s1 = rotate_right(w[i - 2], 17) ^ rotate_right(w[i - 2], 19) ^ (w[i - 2] >> 10);
    w[i] = w[i - 16] + s0 + w[i - 7] + s1;
  }
  auto v = state;
  for (std::size_t i = 0; i < 64; ++i) {
    const std::uint32_t s1 = rotate_right(v[4], 6) ^ rotate_right(v[4], 11) ^ rotate_right(v[4], 25);
    const std::uint32_t choose = (v[4] & v[5]) ^ (~v[4] & v[6]);
    const std::uint32_t t1 = v[7] + s1 + choose + kRound[i] + w[i];
    const std::uint32_t s0 = rotate_right(v[0], 2) ^ rotate_right(v[0], 13) ^ rotate_right(v[0], 22);
    const std::uint32_t majority = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
    const std::uint32_t t2 = s0 + majority;
    v[7] = v[6]; v[6] = v[5]; v[5] = v[4]; v[4] = v[3] + t1;
    v[3] = v[2]; v[2] = v[1]; v[1] = v[0]; v[0] = t1 + t2;
  }
  for (std::size_t i = 0; i < 8; ++i) {
    state[i] += v[i];
  }
}

// ---- JSON ---------------------------------------------------------------

class JsonParser
{
public:
  explicit JsonParser(const std::string & text) : text_(text) {}

  Json parse()
  {
    Json value = parse_value(0);
    skip_space();
    if (position_ != text_.size()) {
      fail("JSON has trailing content");
    }
    return value;
  }

private:
  void skip_space()
  {
    while (position_ < text_.size() && is_space(text_[position_])) {
      ++position_;
    }
  }

  char peek() const { return position_ < text_.size() ? text_[position_] : '\0'; }

  void expect(char c)
  {
    if (peek() != c) {
      fail(std::string("JSON expected '") + c + "'");
    }
    ++position_;
  }

  bool consume_literal(const char * literal)
  {
    const std::string word(literal);
    if (text_.compare(position_, word.size(), word) != 0) {
      return false;
    }
    position_ += word.size();
    return true;
  }

  Json parse_value(int depth)
  {
    if (depth > 32) {
      fail("JSON nesting too deep");
    }
    skip_space();
    Json value;
    const char c = peek();
    if (c == '{') {
      ++position_;
      value.type = Json::Type::Object;
      skip_space();
      if (peek() == '}') {
        ++position_;
        return value;
      }
      while (true) {
        skip_space();
        const std::string key = parse_string();
        skip_space();
        expect(':');
        if (!value.object.emplace(key, parse_value(depth + 1)).second) {
          fail("JSON duplicate key: " + key);
        }
        skip_space();
        if (peek() == ',') {
          ++position_;
          continue;
        }
        expect('}');
        return value;
      }
    }
    if (c == '[') {
      ++position_;
      value.type = Json::Type::Array;
      skip_space();
      if (peek() == ']') {
        ++position_;
        return value;
      }
      while (true) {
        value.array.push_back(parse_value(depth + 1));
        skip_space();
        if (peek() == ',') {
          ++position_;
          continue;
        }
        expect(']');
        return value;
      }
    }
    if (c == '"') {
      value.type = Json::Type::String;
      value.string = parse_string();
      return value;
    }
    if (consume_literal("true")) {
      value.type = Json::Type::Bool;
      value.boolean = true;
      return value;
    }
    if (consume_literal("false")) {
      value.type = Json::Type::Bool;
      return value;
    }
    if (consume_literal("null")) {
      return value;
    }
    value.type = Json::Type::Number;
    value.number = parse_number();
    return value;
  }

  double parse_number()
  {
    const std::size_t start = position_;
    if (peek() == '-') {
      ++position_;
    }
    if (peek() == '0') {
      ++position_;
    } else if (peek() >= '1' && peek() <= '9') {
      while (peek() >= '0' && peek() <= '9') {
        ++position_;
      }
    } else {
      fail("JSON value expected");
    }
    if (peek() == '.') {
      ++position_;
      if (!(peek() >= '0' && peek() <= '9')) {
        fail("JSON bad number");
      }
      while (peek() >= '0' && peek() <= '9') {
        ++position_;
      }
    }
    if (peek() == 'e' || peek() == 'E') {
      ++position_;
      if (peek() == '+' || peek() == '-') {
        ++position_;
      }
      if (!(peek() >= '0' && peek() <= '9')) {
        fail("JSON bad number");
      }
      while (peek() >= '0' && peek() <= '9') {
        ++position_;
      }
    }
    double value = 0.0;
    const auto result = std::from_chars(text_.data() + start, text_.data() + position_, value);
    if (result.ec != std::errc() || result.ptr != text_.data() + position_ || !std::isfinite(value)) {
      fail("JSON number out of range");
    }
    return value;
  }

  unsigned parse_hex4()
  {
    if (position_ + 4 > text_.size()) {
      fail("JSON bad escape");
    }
    unsigned value = 0;
    for (int i = 0; i < 4; ++i) {
      const char c = text_[position_++];
      value <<= 4U;
      if (c >= '0' && c <= '9') {
        value |= static_cast<unsigned>(c - '0');
      } else if (c >= 'a' && c <= 'f') {
        value |= static_cast<unsigned>(c - 'a' + 10);
      } else if (c >= 'A' && c <= 'F') {
        value |= static_cast<unsigned>(c - 'A' + 10);
      } else {
        fail("JSON bad escape");
      }
    }
    return value;
  }

  static void append_utf8(std::string & out, unsigned code)
  {
    if (code < 0x80U) {
      out.push_back(static_cast<char>(code));
    } else if (code < 0x800U) {
      out.push_back(static_cast<char>(0xC0U | (code >> 6U)));
      out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
    } else if (code < 0x10000U) {
      out.push_back(static_cast<char>(0xE0U | (code >> 12U)));
      out.push_back(static_cast<char>(0x80U | ((code >> 6U) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
    } else {
      out.push_back(static_cast<char>(0xF0U | (code >> 18U)));
      out.push_back(static_cast<char>(0x80U | ((code >> 12U) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | ((code >> 6U) & 0x3FU)));
      out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
    }
  }

  std::string parse_string()
  {
    expect('"');
    std::string out;
    while (true) {
      if (position_ >= text_.size()) {
        fail("JSON unterminated string");
      }
      const char c = text_[position_++];
      if (c == '"') {
        return out;
      }
      if (static_cast<unsigned char>(c) < 0x20U) {
        fail("JSON control character in string");
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (position_ >= text_.size()) {
        fail("JSON bad escape");
      }
      const char escape = text_[position_++];
      switch (escape) {
        case '"': out.push_back('"'); break;
        case '\\': out.push_back('\\'); break;
        case '/': out.push_back('/'); break;
        case 'b': out.push_back('\b'); break;
        case 'f': out.push_back('\f'); break;
        case 'n': out.push_back('\n'); break;
        case 'r': out.push_back('\r'); break;
        case 't': out.push_back('\t'); break;
        case 'u': {
          unsigned code = parse_hex4();
          if (code >= 0xD800U && code <= 0xDBFFU) {
            if (text_.compare(position_, 2, "\\u") != 0) {
              fail("JSON bad surrogate");
            }
            position_ += 2;
            const unsigned low = parse_hex4();
            if (low < 0xDC00U || low > 0xDFFFU) {
              fail("JSON bad surrogate");
            }
            code = 0x10000U + ((code - 0xD800U) << 10U) + (low - 0xDC00U);
          } else if (code >= 0xDC00U && code <= 0xDFFFU) {
            fail("JSON bad surrogate");
          }
          append_utf8(out, code);
          break;
        }
        default: fail("JSON bad escape");
      }
    }
  }

  const std::string & text_;
  std::size_t position_{0};
};

// ---- URDF ---------------------------------------------------------------

std::string decode_entities(const std::string & raw)
{
  if (raw.find('&') == std::string::npos) {
    return raw;
  }
  static const std::array<std::pair<const char *, char>, 5> kEntities{{
    {"&lt;", '<'}, {"&gt;", '>'}, {"&amp;", '&'}, {"&quot;", '"'}, {"&apos;", '\''}}};
  std::string out;
  for (std::size_t i = 0; i < raw.size();) {
    if (raw[i] != '&') {
      out.push_back(raw[i++]);
      continue;
    }
    bool matched = false;
    for (const auto & entity : kEntities) {
      const std::string name(entity.first);
      if (raw.compare(i, name.size(), name) == 0) {
        out.push_back(entity.second);
        i += name.size();
        matched = true;
        break;
      }
    }
    if (!matched) {
      fail("unsupported XML entity in URDF attribute");
    }
  }
  return out;
}

using Attributes = std::map<std::string, std::string>;

const std::string * attribute(const Attributes & attributes, const char * name)
{
  const auto found = attributes.find(name);
  return found == attributes.end() ? nullptr : &found->second;
}

bool is_name_char(char c)
{
  return !is_space(c) && c != '/' && c != '>' && c != '=' && c != '<' && c != '"' && c != '\'';
}

}  // namespace

std::string read_file(const std::string & path)
{
  if (path.empty()) {
    fail("empty path");
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    fail("cannot open " + path);
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  if (stream.bad()) {
    fail("cannot read " + path);
  }
  std::string bytes = buffer.str();
  if (bytes.size() > 16U * 1024U * 1024U) {
    fail("file too large: " + path);
  }
  return bytes;
}

std::string sha256_hex(const std::string & bytes)
{
  std::array<std::uint32_t, 8> state{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  const auto * data = reinterpret_cast<const unsigned char *>(bytes.data());
  std::size_t offset = 0;
  for (; offset + 64 <= bytes.size(); offset += 64) {
    sha256_block(state, data + offset);
  }
  std::array<unsigned char, 128> tail{};
  const std::size_t rest = bytes.size() - offset;
  std::copy(data + offset, data + offset + rest, tail.begin());
  tail[rest] = 0x80U;
  const std::size_t padded = rest + 9 <= 64 ? 64 : 128;
  const std::uint64_t bits = static_cast<std::uint64_t>(bytes.size()) * 8U;
  for (std::size_t i = 0; i < 8; ++i) {
    tail[padded - 1 - i] = static_cast<unsigned char>((bits >> (8U * i)) & 0xFFU);
  }
  sha256_block(state, tail.data());
  if (padded == 128) {
    sha256_block(state, tail.data() + 64);
  }
  static const char * const kHex = "0123456789abcdef";
  std::string out;
  out.reserve(64);
  for (const std::uint32_t word : state) {
    for (int shift = 28; shift >= 0; shift -= 4) {
      out.push_back(kHex[(word >> static_cast<unsigned>(shift)) & 0xFU]);
    }
  }
  return out;
}

std::string model_digest(const std::string & urdf_text)
{
  std::string normalised;
  normalised.reserve(urdf_text.size());
  for (std::size_t i = 0; i < urdf_text.size(); ++i) {
    if (urdf_text[i] == '\r') {
      normalised.push_back('\n');
      if (i + 1 < urdf_text.size() && urdf_text[i + 1] == '\n') {
        ++i;
      }
    } else {
      normalised.push_back(urdf_text[i]);
    }
  }
  std::size_t first = 0;
  std::size_t last = normalised.size();
  while (first < last && is_space(normalised[first])) {
    ++first;
  }
  while (last > first && is_space(normalised[last - 1])) {
    --last;
  }
  return sha256_hex(normalised.substr(first, last - first));
}

const Json * Json::find(const std::string & key) const
{
  if (type != Type::Object) {
    return nullptr;
  }
  const auto found = object.find(key);
  return found == object.end() ? nullptr : &found->second;
}

const Json & Json::at(const std::string & key) const
{
  const Json * value = find(key);
  if (value == nullptr) {
    fail("missing key: " + key);
  }
  return *value;
}

double Json::as_number(const std::string & what) const
{
  if (type != Type::Number) {
    fail(what + " must be a number");
  }
  return number;
}

bool Json::as_bool(const std::string & what) const
{
  if (type != Type::Bool) {
    fail(what + " must be true or false");
  }
  return boolean;
}

const std::string & Json::as_string(const std::string & what) const
{
  if (type != Type::String) {
    fail(what + " must be a string");
  }
  return string;
}

Vector3 Json::as_vector3(const std::string & what) const
{
  if (type != Type::Array || array.size() != 3U) {
    fail(what + " must be an array of three numbers");
  }
  return {array[0].as_number(what), array[1].as_number(what), array[2].as_number(what)};
}

Json parse_json(const std::string & text)
{
  return JsonParser(text).parse();
}

std::vector<UrdfJoint> parse_urdf_joints(const std::string & text)
{
  std::vector<UrdfJoint> joints;
  std::vector<std::string> stack;
  bool root_seen = false;
  bool in_joint = false;
  bool has_origin = false, has_parent = false, has_child = false, has_axis = false;
  UrdfJoint current;
  std::size_t position = 0;
  const auto starts_with = [&text, &position](const char * prefix) {
    const std::string word(prefix);
    return text.compare(position, word.size(), word) == 0;
  };
  const auto skip_past = [&text, &position](const char * terminator) {
    const auto found = text.find(terminator, position);
    if (found == std::string::npos) {
      fail("unterminated XML construct in URDF");
    }
    position = found + std::string(terminator).size();
  };
  while (true) {
    const auto open = text.find('<', position);
    if (open == std::string::npos) {
      break;
    }
    position = open;
    if (starts_with("<!--")) {
      position += 4;
      skip_past("-->");
      continue;
    }
    if (starts_with("<?")) {
      skip_past("?>");
      continue;
    }
    if (starts_with("<![CDATA[")) {
      skip_past("]]>");
      continue;
    }
    if (starts_with("<!")) {
      const auto end = text.find('>', position);
      if (end == std::string::npos || text.find('[', position) < end) {
        fail("unsupported XML declaration in URDF");
      }
      position = end + 1;
      continue;
    }
    ++position;
    const bool closing = position < text.size() && text[position] == '/';
    if (closing) {
      ++position;
    }
    const std::size_t name_start = position;
    while (position < text.size() && is_name_char(text[position])) {
      ++position;
    }
    const std::string name = text.substr(name_start, position - name_start);
    if (name.empty()) {
      fail("bad XML tag in URDF");
    }
    if (closing) {
      while (position < text.size() && is_space(text[position])) {
        ++position;
      }
      if (position >= text.size() || text[position] != '>' || stack.empty() || stack.back() != name) {
        fail("mismatched XML closing tag in URDF: " + name);
      }
      ++position;
      stack.pop_back();
      if (in_joint && stack.size() == 1U) {
        if (!has_child) {
          fail("URDF joint without child link: " + current.name);
        }
        joints.push_back(current);
        in_joint = false;
      }
      continue;
    }
    Attributes attributes;
    bool self_closing = false;
    while (true) {
      while (position < text.size() && is_space(text[position])) {
        ++position;
      }
      if (position >= text.size()) {
        fail("unterminated XML tag in URDF: " + name);
      }
      if (text[position] == '>') {
        ++position;
        break;
      }
      if (text[position] == '/') {
        if (position + 1 >= text.size() || text[position + 1] != '>') {
          fail("bad XML tag in URDF: " + name);
        }
        position += 2;
        self_closing = true;
        break;
      }
      const std::size_t key_start = position;
      while (position < text.size() && is_name_char(text[position])) {
        ++position;
      }
      const std::string key = text.substr(key_start, position - key_start);
      while (position < text.size() && is_space(text[position])) {
        ++position;
      }
      if (key.empty() || position >= text.size() || text[position] != '=') {
        fail("bad XML attribute in URDF tag: " + name);
      }
      ++position;
      while (position < text.size() && is_space(text[position])) {
        ++position;
      }
      if (position >= text.size() || (text[position] != '"' && text[position] != '\'')) {
        fail("bad XML attribute in URDF tag: " + name);
      }
      const char quote = text[position++];
      const auto value_end = text.find(quote, position);
      if (value_end == std::string::npos) {
        fail("unterminated XML attribute in URDF tag: " + name);
      }
      const std::string raw = text.substr(position, value_end - position);
      if (raw.find('<') != std::string::npos ||
          !attributes.emplace(key, decode_entities(raw)).second) {
        fail("bad XML attribute in URDF tag: " + name);
      }
      position = value_end + 1;
    }
    const std::size_t depth = stack.size();
    if (depth == 0U) {
      if (root_seen || name != "robot") {
        fail("URDF root element must be a single <robot>");
      }
      root_seen = true;
    } else if (depth == 1U && name == "joint") {
      const auto * joint_name = attribute(attributes, "name");
      const auto * joint_type = attribute(attributes, "type");
      if (joint_name == nullptr || joint_type == nullptr) {
        fail("URDF joint without name or type");
      }
      current = UrdfJoint{};
      current.name = *joint_name;
      current.type = *joint_type;
      in_joint = true;
      has_origin = has_parent = has_child = has_axis = false;
      if (self_closing) {
        fail("URDF joint without child link: " + current.name);
      }
    } else if (depth == 2U && in_joint) {
      // 与 ElementTree 的 find() 一致：同名子元素只取第一个。
      if (name == "origin" && !has_origin) {
        has_origin = true;
        if (const auto * value = attribute(attributes, "xyz")) {
          current.xyz = parse_vector3(*value, current.name + " origin xyz");
        }
        if (const auto * value = attribute(attributes, "rpy")) {
          current.rpy = parse_vector3(*value, current.name + " origin rpy");
        }
      } else if (name == "parent" && !has_parent) {
        has_parent = true;
        if (const auto * value = attribute(attributes, "link")) {
          current.parent = *value;
        }
      } else if (name == "child" && !has_child) {
        const auto * value = attribute(attributes, "link");
        if (value == nullptr) {
          fail("URDF joint child without link: " + current.name);
        }
        has_child = true;
        current.child = *value;
      } else if (name == "axis" && !has_axis) {
        has_axis = true;
        if (const auto * value = attribute(attributes, "xyz")) {
          current.axis = parse_vector3(*value, current.name + " axis xyz");
        }
      }
    }
    if (!self_closing) {
      stack.push_back(name);
    }
  }
  if (!root_seen || !stack.empty()) {
    fail("URDF is not a complete <robot> document");
  }
  return joints;
}

SensorChain::SensorChain(
  const std::vector<UrdfJoint> & joints, const std::string & sensor_frame,
  const std::vector<std::string> & joint_names)
{
  std::map<std::string, const UrdfJoint *> by_child;
  for (const auto & joint : joints) {
    if (!by_child.emplace(joint.child, &joint).second) {
      fail("URDF link has two parent joints: " + joint.child);
    }
  }
  struct Link
  {
    Matrix3 fixed;
    bool rotating;
    std::size_t index;
    Vector3 axis;
  };
  std::vector<Link> chain;  // 从传感器往根方向
  std::string link = sensor_frame;
  for (auto found = by_child.find(link); found != by_child.end(); found = by_child.find(link)) {
    const UrdfJoint & joint = *found->second;
    Link entry{rpy_matrix(joint.rpy), false, 0U, {0.0, 0.0, 0.0}};
    if (joint.type == "revolute" || joint.type == "continuous") {
      const auto name = std::find(joint_names.begin(), joint_names.end(), joint.name);
      if (name == joint_names.end()) {
        fail("joint on the sensor chain is not in joint_names: " + joint.name);
      }
      const double length = std::sqrt(
        joint.axis[0] * joint.axis[0] + joint.axis[1] * joint.axis[1] + joint.axis[2] * joint.axis[2]);
      if (!(length >= 1e-9)) {
        fail("zero joint axis: " + joint.name);
      }
      entry.rotating = true;
      entry.index = static_cast<std::size_t>(std::distance(joint_names.begin(), name));
      entry.axis = {joint.axis[0] / length, joint.axis[1] / length, joint.axis[2] / length};
    } else if (joint.type != "fixed" && joint.type != "prismatic") {
      fail("unsupported joint on the sensor chain: " + joint.name);
    }
    chain.push_back(entry);
    if (chain.size() > joints.size()) {
      fail("joint loop in URDF");
    }
    if (joint.parent.empty()) {
      fail("URDF joint without parent link: " + joint.name);
    }
    link = joint.parent;
  }
  if (chain.empty()) {
    fail("sensor frame is not a child link in the URDF: " + sensor_frame);
  }
  root_ = link;
  // 固定旋转折叠在一起并存转置：运行时只做向量运算。
  Matrix3 pending = kIdentity;
  std::vector<std::size_t> used;
  for (auto entry = chain.rbegin(); entry != chain.rend(); ++entry) {
    pending = multiply(pending, entry->fixed);
    if (entry->rotating) {
      const Vector3 & a = entry->axis;
      const Matrix3 skew{0.0, -a[2], a[1], a[2], 0.0, -a[0], -a[1], a[0], 0.0};
      steps_.push_back({transpose(pending), entry->index, skew, multiply(skew, skew)});
      if (std::find(used.begin(), used.end(), entry->index) != used.end()) {
        fail("joint appears twice on the sensor chain");
      }
      used.push_back(entry->index);
      pending = kIdentity;
    }
  }
  if (steps_.empty()) {
    fail("sensor chain has no rotating joint");
  }
  tail_transposed_ = transpose(pending);
}

std::vector<std::size_t> SensorChain::joint_indices() const
{
  std::vector<std::size_t> out;
  for (const auto & step : steps_) {
    out.push_back(step.index);
  }
  return out;
}

Vector3 SensorChain::down(const std::vector<double> & positions) const
{
  Vector3 v{0.0, 0.0, -1.0};  // 根坐标系里的重力方向
  for (const auto & step : steps_) {
    v = rotate(step.fixed_transposed, v);
    const double angle = positions.at(step.index);
    const double s = std::sin(angle);
    const double c = 1.0 - std::cos(angle);
    const Vector3 kv = rotate(step.skew, v);
    const Vector3 kkv = rotate(step.skew_squared, v);
    v = {v[0] - s * kv[0] + c * kkv[0], v[1] - s * kv[1] + c * kkv[1], v[2] - s * kv[2] + c * kkv[2]};
  }
  return rotate(tail_transposed_, v);
}

}  // namespace detail
}  // namespace integ_wrench_compensation
