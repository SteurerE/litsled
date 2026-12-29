#pragma once

// Minimal self-contained host test framework (no external dependencies).

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace testfw {

struct TestCase {
    const char* name;
    void (*fn)();
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

inline int& failureCount() {
    static int count = 0;
    return count;
}

inline int& currentTestFailures() {
    static int count = 0;
    return count;
}

struct Registrar {
    Registrar(const char* name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline void recordFailure(const char* file, int line, const char* message) {
    std::fprintf(stderr, "    FAIL %s:%d: %s\n", file, line, message);
    currentTestFailures()++;
    failureCount()++;
}

inline void recordNearFailure(const char* file, int line, const char* expr, double actual,
                              double expected, double tolerance) {
    std::fprintf(stderr, "    FAIL %s:%d: %s = %.7g, expected %.7g +/- %.7g\n", file, line, expr,
                 actual, expected, tolerance);
    currentTestFailures()++;
    failureCount()++;
}

inline int runAll() {
    int failedTests = 0;
    for (const TestCase& t : registry()) {
        currentTestFailures() = 0;
        std::printf("[ RUN ] %s\n", t.name);
        t.fn();
        if (currentTestFailures() == 0) {
            std::printf("[  OK ] %s\n", t.name);
        } else {
            std::printf("[FAIL ] %s (%d failed checks)\n", t.name, currentTestFailures());
            failedTests++;
        }
    }
    std::printf("\n%zu tests, %d failed, %d failed checks\n", registry().size(), failedTests,
                failureCount());
    return failedTests == 0 ? 0 : 1;
}

}  // namespace testfw

#define TEST_CASE(name)                                                       \
    static void name();                                                       \
    static testfw::Registrar registrar_##name(#name, name);                   \
    static void name()

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) testfw::recordFailure(__FILE__, __LINE__, #cond);  \
    } while (0)

#define CHECK_EQ(actual, expected)                                            \
    do {                                                                      \
        const auto _actual = (actual);                                        \
        const auto _expected = (expected);                                    \
        if (!(_actual == _expected)) {                                        \
            char _msg[256];                                                   \
            std::snprintf(_msg, sizeof(_msg), "%s != %s", #actual, #expected); \
            testfw::recordFailure(__FILE__, __LINE__, _msg);                  \
        }                                                                     \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                      \
    do {                                                                             \
        const double _a = static_cast<double>(actual);                               \
        const double _e = static_cast<double>(expected);                             \
        const double _t = static_cast<double>(tolerance);                            \
        if (!(std::fabs(_a - _e) <= _t)) {                                           \
            testfw::recordNearFailure(__FILE__, __LINE__, #actual, _a, _e, _t);      \
        }                                                                            \
    } while (0)

#define CHECK_STR_EQ(actual, expected)                                                      \
    do {                                                                                    \
        const std::string _actualStr = (actual);                                            \
        const std::string _expectedStr = (expected);                                        \
        if (_actualStr != _expectedStr) {                                                   \
            char _msg[512];                                                                 \
            std::snprintf(_msg, sizeof(_msg), "%s = \"%s\", expected \"%s\"", #actual,      \
                          _actualStr.c_str(), _expectedStr.c_str());                        \
            testfw::recordFailure(__FILE__, __LINE__, _msg);                                \
        }                                                                                   \
    } while (0)
