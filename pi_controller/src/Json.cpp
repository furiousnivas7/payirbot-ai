#include "payirbot/Json.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace payirbot {

namespace {

class Parser {
public:
    Parser(const std::string& text, std::size_t maxDepth) : text_(text), maxDepth_(maxDepth) {}

    Json parseDocument() {
        skipWhitespace();
        Json value = parseValue(0);
        skipWhitespace();
        if (pos_ != text_.size()) {
            fail("unexpected text after the JSON value");
        }
        return value;
    }

private:
    [[noreturn]] void fail(const std::string& message) const {
        throw JsonError(message + " at offset " + std::to_string(pos_));
    }

    bool atEnd() const { return pos_ >= text_.size(); }
    char peek() const { return atEnd() ? '\0' : text_[pos_]; }

    void skipWhitespace() {
        while (!atEnd() && (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' || text_[pos_] == '\r')) {
            ++pos_;
        }
    }

    void expectLiteral(const char* literal) {
        for (const char* p = literal; *p != '\0'; ++p) {
            if (atEnd() || text_[pos_] != *p) {
                fail(std::string("invalid literal, expected ") + literal);
            }
            ++pos_;
        }
    }

    Json parseValue(std::size_t depth) {
        if (depth > maxDepth_) {
            fail("nesting too deep");
        }
        switch (peek()) {
            case '{': return parseObject(depth);
            case '[': return parseArray(depth);
            case '"': return Json(parseString());
            case 't': expectLiteral("true"); return Json(true);
            case 'f': expectLiteral("false"); return Json(false);
            case 'n': expectLiteral("null"); return Json(nullptr);
            default: break;
        }
        if (peek() == '-' || (peek() >= '0' && peek() <= '9')) {
            return Json(parseNumber());
        }
        if (atEnd()) {
            fail("unexpected end of input");
        }
        fail("unexpected character");
    }

    Json parseObject(std::size_t depth) {
        ++pos_;  // '{'
        Json::Object members;
        skipWhitespace();
        if (peek() == '}') {
            ++pos_;
            return Json(std::move(members));
        }
        while (true) {
            skipWhitespace();
            if (peek() != '"') {
                fail("expected a string key");
            }
            std::string key = parseString();
            for (const auto& member : members) {
                if (member.first == key) {
                    fail("duplicate key \"" + key + "\"");
                }
            }
            skipWhitespace();
            if (peek() != ':') {
                fail("expected ':'");
            }
            ++pos_;
            skipWhitespace();
            Json value = parseValue(depth + 1);
            members.emplace_back(std::move(key), std::move(value));
            skipWhitespace();
            if (peek() == ',') {
                ++pos_;
                continue;
            }
            if (peek() == '}') {
                ++pos_;
                return Json(std::move(members));
            }
            fail("expected ',' or '}'");
        }
    }

    Json parseArray(std::size_t depth) {
        ++pos_;  // '['
        Json::Array items;
        skipWhitespace();
        if (peek() == ']') {
            ++pos_;
            return Json(std::move(items));
        }
        while (true) {
            skipWhitespace();
            items.push_back(parseValue(depth + 1));
            skipWhitespace();
            if (peek() == ',') {
                ++pos_;
                continue;
            }
            if (peek() == ']') {
                ++pos_;
                return Json(std::move(items));
            }
            fail("expected ',' or ']'");
        }
    }

    unsigned parseHex4() {
        if (pos_ + 4 > text_.size()) {
            fail("truncated \\u escape");
        }
        unsigned code = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = text_[pos_++];
            code <<= 4;
            if (c >= '0' && c <= '9') {
                code |= static_cast<unsigned>(c - '0');
            } else if (c >= 'a' && c <= 'f') {
                code |= static_cast<unsigned>(c - 'a' + 10);
            } else if (c >= 'A' && c <= 'F') {
                code |= static_cast<unsigned>(c - 'A' + 10);
            } else {
                fail("invalid hex digit in \\u escape");
            }
        }
        return code;
    }

    static void appendUtf8(std::string& out, unsigned cp) {
        if (cp < 0x80) {
            out += static_cast<char>(cp);
        } else if (cp < 0x800) {
            out += static_cast<char>(0xC0 | (cp >> 6));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            out += static_cast<char>(0xE0 | (cp >> 12));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        } else {
            out += static_cast<char>(0xF0 | (cp >> 18));
            out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        }
    }

    std::string parseString() {
        ++pos_;  // opening quote
        std::string out;
        while (true) {
            if (atEnd()) {
                fail("unterminated string");
            }
            const char c = text_[pos_++];
            if (c == '"') {
                return out;
            }
            if (static_cast<unsigned char>(c) < 0x20) {
                fail("control character in string");
            }
            if (c != '\\') {
                out += c;
                continue;
            }
            if (atEnd()) {
                fail("unterminated escape");
            }
            const char e = text_[pos_++];
            switch (e) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case '/': out += '/'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'n': out += '\n'; break;
                case 'r': out += '\r'; break;
                case 't': out += '\t'; break;
                case 'u': {
                    unsigned cp = parseHex4();
                    if (cp >= 0xD800 && cp <= 0xDBFF) {
                        if (pos_ + 2 > text_.size() || text_[pos_] != '\\' || text_[pos_ + 1] != 'u') {
                            fail("unpaired surrogate");
                        }
                        pos_ += 2;
                        const unsigned low = parseHex4();
                        if (low < 0xDC00 || low > 0xDFFF) {
                            fail("invalid low surrogate");
                        }
                        cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
                    } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
                        fail("unpaired surrogate");
                    }
                    appendUtf8(out, cp);
                    break;
                }
                default:
                    fail("invalid escape");
            }
        }
    }

    double parseNumber() {
        const std::size_t start = pos_;
        if (peek() == '-') {
            ++pos_;
        }
        if (peek() == '0') {
            ++pos_;
        } else if (peek() >= '1' && peek() <= '9') {
            while (peek() >= '0' && peek() <= '9') {
                ++pos_;
            }
        } else {
            fail("invalid number");
        }
        if (peek() == '.') {
            ++pos_;
            if (!(peek() >= '0' && peek() <= '9')) {
                fail("invalid number");
            }
            while (peek() >= '0' && peek() <= '9') {
                ++pos_;
            }
        }
        if (peek() == 'e' || peek() == 'E') {
            ++pos_;
            if (peek() == '+' || peek() == '-') {
                ++pos_;
            }
            if (!(peek() >= '0' && peek() <= '9')) {
                fail("invalid number");
            }
            while (peek() >= '0' && peek() <= '9') {
                ++pos_;
            }
        }
        const std::string token = text_.substr(start, pos_ - start);
        const double value = std::strtod(token.c_str(), nullptr);
        if (!std::isfinite(value)) {
            fail("number out of range");
        }
        return value;
    }

    const std::string& text_;
    std::size_t maxDepth_;
    std::size_t pos_ = 0;
};

void dumpString(const std::string& s, std::string& out) {
    out += '"';
    for (const char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buffer[8];
                    std::snprintf(buffer, sizeof buffer, "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
                    out += buffer;
                } else {
                    out += c;
                }
        }
    }
    out += '"';
}

void dumpNumber(double value, std::string& out) {
    if (!std::isfinite(value)) {
        out += "null";
        return;
    }
    char buffer[32];
    if (value == std::floor(value) && std::fabs(value) < 1e15) {
        std::snprintf(buffer, sizeof buffer, "%.0f", value);
    } else {
        std::snprintf(buffer, sizeof buffer, "%.17g", value);
    }
    out += buffer;
}

void dumpValue(const Json& value, std::string& out) {
    switch (value.type()) {
        case Json::Type::Null: out += "null"; break;
        case Json::Type::Bool: out += value.asBool() ? "true" : "false"; break;
        case Json::Type::Number: dumpNumber(value.asNumber(), out); break;
        case Json::Type::String: dumpString(value.asString(), out); break;
        case Json::Type::Array: {
            out += '[';
            bool first = true;
            for (const Json& item : value.asArray()) {
                if (!first) {
                    out += ',';
                }
                first = false;
                dumpValue(item, out);
            }
            out += ']';
            break;
        }
        case Json::Type::Object: {
            out += '{';
            bool first = true;
            for (const auto& member : value.asObject()) {
                if (!first) {
                    out += ',';
                }
                first = false;
                dumpString(member.first, out);
                out += ':';
                dumpValue(member.second, out);
            }
            out += '}';
            break;
        }
    }
}

}  // namespace

Json Json::object(std::initializer_list<std::pair<std::string, Json>> members) {
    Json result{Object{}};
    for (const auto& member : members) {
        result.set(member.first, member.second);
    }
    return result;
}

Json Json::array(std::initializer_list<Json> items) {
    return Json(Array(items));
}

Json Json::parse(const std::string& text, std::size_t maxDepth) {
    return Parser(text, maxDepth).parseDocument();
}

std::string Json::dump() const {
    std::string out;
    dumpValue(*this, out);
    return out;
}

Json::Type Json::type() const {
    return static_cast<Type>(value_.index());
}

bool Json::asBool() const {
    if (!isBool()) {
        throw JsonError("not a boolean");
    }
    return std::get<bool>(value_);
}

double Json::asNumber() const {
    if (!isNumber()) {
        throw JsonError("not a number");
    }
    return std::get<double>(value_);
}

const std::string& Json::asString() const {
    if (!isString()) {
        throw JsonError("not a string");
    }
    return std::get<std::string>(value_);
}

const Json::Array& Json::asArray() const {
    if (!isArray()) {
        throw JsonError("not an array");
    }
    return std::get<Array>(value_);
}

const Json::Object& Json::asObject() const {
    if (!isObject()) {
        throw JsonError("not an object");
    }
    return std::get<Object>(value_);
}

const Json* Json::find(const std::string& key) const {
    if (!isObject()) {
        return nullptr;
    }
    for (const auto& member : std::get<Object>(value_)) {
        if (member.first == key) {
            return &member.second;
        }
    }
    return nullptr;
}

const Json& Json::at(const std::string& key) const {
    const Json* value = find(key);
    if (value == nullptr) {
        throw JsonError("missing key \"" + key + "\"");
    }
    return *value;
}

void Json::set(const std::string& key, Json value) {
    if (!isObject()) {
        throw JsonError("set() on a non-object");
    }
    for (auto& member : std::get<Object>(value_)) {
        if (member.first == key) {
            member.second = std::move(value);
            return;
        }
    }
    std::get<Object>(value_).emplace_back(key, std::move(value));
}

}  // namespace payirbot
