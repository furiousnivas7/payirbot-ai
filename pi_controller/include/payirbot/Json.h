#pragma once
// Minimal JSON value, parser and serializer for the controller's socket
// protocol. No external dependency. Deliberately strict:
//   - UTF-8 text, standard JSON grammar only (no comments, no trailing commas)
//   - duplicate object keys are rejected
//   - nesting deeper than maxDepth is rejected
//   - non-finite numbers are serialized as null
// Objects keep insertion order (std::vector of pairs), lookups are linear:
// protocol messages are small.

#include <cstddef>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace payirbot {

class JsonError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class Json {
public:
    using Array = std::vector<Json>;
    using Object = std::vector<std::pair<std::string, Json>>;
    enum class Type { Null, Bool, Number, String, Array, Object };

    Json() = default;  // null
    Json(std::nullptr_t) {}
    Json(bool value) : value_(value) {}
    Json(double value) : value_(value) {}
    Json(int value) : value_(static_cast<double>(value)) {}
    Json(unsigned value) : value_(static_cast<double>(value)) {}
    Json(long long value) : value_(static_cast<double>(value)) {}
    Json(unsigned long long value) : value_(static_cast<double>(value)) {}
    Json(unsigned long value) : value_(static_cast<double>(value)) {}
    Json(long value) : value_(static_cast<double>(value)) {}
    Json(const char* value) : value_(std::string(value)) {}
    Json(std::string value) : value_(std::move(value)) {}
    Json(Array value) : value_(std::move(value)) {}
    Json(Object value) : value_(std::move(value)) {}

    static Json object(std::initializer_list<std::pair<std::string, Json>> members);
    static Json array(std::initializer_list<Json> items);

    static Json parse(const std::string& text, std::size_t maxDepth = 16);
    std::string dump() const;

    Type type() const;
    bool isNull() const { return type() == Type::Null; }
    bool isBool() const { return type() == Type::Bool; }
    bool isNumber() const { return type() == Type::Number; }
    bool isString() const { return type() == Type::String; }
    bool isArray() const { return type() == Type::Array; }
    bool isObject() const { return type() == Type::Object; }

    // Typed access; throws JsonError on a type mismatch.
    bool asBool() const;
    double asNumber() const;
    const std::string& asString() const;
    const Array& asArray() const;
    const Object& asObject() const;

    // Object helpers. find() returns nullptr when absent (or not an object).
    const Json* find(const std::string& key) const;
    bool contains(const std::string& key) const { return find(key) != nullptr; }
    const Json& at(const std::string& key) const;  // throws JsonError when absent
    // Appends, or replaces an existing key. Throws if this is not an object.
    void set(const std::string& key, Json value);

    friend bool operator==(const Json& a, const Json& b) { return a.value_ == b.value_; }
    friend bool operator!=(const Json& a, const Json& b) { return !(a == b); }

private:
    std::variant<std::nullptr_t, bool, double, std::string, Array, Object> value_{nullptr};
};

}  // namespace payirbot
