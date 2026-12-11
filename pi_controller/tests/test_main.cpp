#include "TestHarness.h"

#include <exception>
#include <iostream>

int main() {
    int failedTests = 0;
    for (const auto& test : testing::registry()) {
        const int failuresBefore = testing::failureCount();
        std::cout << "[ RUN  ] " << test.name << '\n';
        try {
            test.body();
        } catch (const std::exception& error) {
            testing::reportFailure(__FILE__, __LINE__, std::string("uncaught exception: ") + error.what());
        } catch (...) {
            testing::reportFailure(__FILE__, __LINE__, "uncaught unknown exception");
        }
        const bool passed = testing::failureCount() == failuresBefore;
        failedTests += passed ? 0 : 1;
        std::cout << (passed ? "[  OK  ] " : "[ FAIL ] ") << test.name << '\n';
    }
    std::cout << '\n' << testing::registry().size() - static_cast<std::size_t>(failedTests) << '/'
              << testing::registry().size() << " tests passed\n";
    return failedTests == 0 ? 0 : 1;
}
