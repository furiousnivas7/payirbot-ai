#pragma once
// Minimal self-contained unit-test harness (no external dependency).
//
//   TEST_CASE("name") { CHECK(a == b); CHECK_THROWS_AS(f(), SomeError); }

#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace testing {

struct TestCase {
    std::string name;
    std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

inline int& failureCount() {
    static int failures = 0;
    return failures;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> body) {
        registry().push_back({name, std::move(body)});
    }
};

inline void reportFailure(const char* file, int line, const std::string& message) {
    ++failureCount();
    std::cerr << "    FAILED " << file << ':' << line << ": " << message << '\n';
}

}  // namespace testing

#define TH_CONCAT_INNER(a, b) a##b
#define TH_CONCAT(a, b) TH_CONCAT_INNER(a, b)

#define TEST_CASE(name)                                                         \
    static void TH_CONCAT(test_fn_, __LINE__)();                                \
    static const ::testing::Registrar TH_CONCAT(test_reg_, __LINE__)(           \
        name, &TH_CONCAT(test_fn_, __LINE__));                                  \
    static void TH_CONCAT(test_fn_, __LINE__)()

#define CHECK(condition)                                                        \
    do {                                                                        \
        if (!(condition)) {                                                     \
            ::testing::reportFailure(__FILE__, __LINE__, #condition);           \
        }                                                                       \
    } while (false)

#define CHECK_THROWS_AS(expression, ExceptionType)                              \
    do {                                                                        \
        bool caught_expected = false;                                           \
        try {                                                                   \
            (void)(expression);                                                 \
        } catch (const ExceptionType&) {                                        \
            caught_expected = true;                                             \
        } catch (...) {                                                         \
        }                                                                       \
        if (!caught_expected) {                                                 \
            ::testing::reportFailure(__FILE__, __LINE__,                        \
                                     #expression " did not throw " #ExceptionType); \
        }                                                                       \
    } while (false)

#define CHECK_NOTHROW(expression)                                               \
    do {                                                                        \
        try {                                                                   \
            (void)(expression);                                                 \
        } catch (...) {                                                         \
            ::testing::reportFailure(__FILE__, __LINE__, #expression " threw"); \
        }                                                                       \
    } while (false)
