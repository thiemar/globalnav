// Minimal zero-dependency test harness (mirrors sfwa/airlink & sfwa/airside).
#pragma once

#include <cmath>
#include <cstdio>

namespace globalnav::test {

inline int failures = 0;
inline int checks = 0;

inline void fail(const char* file, int line, const char* expr)
{
    std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
    failures++;
}

}  // namespace globalnav::test

#define CHECK(expr)                                                      \
    do {                                                                 \
        ::globalnav::test::checks++;                                     \
        if (!(expr)) ::globalnav::test::fail(__FILE__, __LINE__, #expr); \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                           \
    do {                                                                                                \
        ::globalnav::test::checks++;                                                                    \
        const double _a = static_cast<double>(a);                                                       \
        const double _b = static_cast<double>(b);                                                       \
        const double _tol = static_cast<double>(tol);                                                   \
        if (!(std::fabs(_a - _b) <= _tol)) {                                                            \
            std::fprintf(stderr, "FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__, _a, _b, _tol);     \
            ::globalnav::test::failures++;                                                              \
        }                                                                                               \
    } while (0)

#define TEST_MAIN(body)                                                                                 \
    int main()                                                                                          \
    {                                                                                                   \
        body;                                                                                           \
        std::printf("%s: %d checks, %d failures\n", __FILE__, ::globalnav::test::checks,                \
                    ::globalnav::test::failures);                                                       \
        return ::globalnav::test::failures == 0 ? 0 : 1;                                                \
    }
