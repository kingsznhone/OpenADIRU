//===-- tests/test_common.h - Shared test assertions & PRNG -----*- C17 -*-===//
//
// Part of the OpenADIRU Project, under the GPLv3
//
//===----------------------------------------------------------------------===//

#ifndef OPENADIRU_TEST_COMMON_H
#define OPENADIRU_TEST_COMMON_H

#include "openadiru/converter.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static int g_test_failures = 0;

#define EXPECT_TRUE(cond, msg)                                                           \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            fprintf(stderr, "  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg));          \
            g_test_failures++;                                                           \
        }                                                                                \
    } while (0)

#define EXPECT_NEAR(actual, expected, tol, name)                                         \
    do {                                                                                 \
        double _a = (actual);                                                            \
        double _e = (expected);                                                          \
        double _t = (tol);                                                               \
        if (fabs(_a - _e) > _t || !isfinite(_a)) {                                       \
            fprintf(stderr, "  [FAIL] %s:%d: %s = %.6f (expected %.6f +/- %.6f)\n",      \
                    __FILE__, __LINE__, (name), _a, _e, _t);                             \
            g_test_failures++;                                                           \
        }                                                                                \
    } while (0)

static inline double test_angle_diff_deg(double a, double b) {
    return fmod(a - b + 540.0, 360.0) - 180.0;
}

static uint64_t g_test_rng_state = 0x1234'5678'9ABC'DEF0ULL;

static inline double test_rng_uniform(void) {
    uint64_t x = g_test_rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    g_test_rng_state = x;
    return (double)((x * 2'685'821'657'736'338'717ULL) >> 11) * (1.0 / 9'007'199'254'740'992.0);
}

static inline double test_rng_normal(void) {
    double u1 = test_rng_uniform();
    double u2 = test_rng_uniform();
    if (u1 < 1.0e-12) u1 = 1.0e-12;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * OPENADIRU_PI * u2);
}

static inline int test_finish(const char *suite_name) {
    if (g_test_failures == 0) {
        printf("[PASS] %s\n", suite_name);
        return EXIT_SUCCESS;
    }
    fprintf(stderr, "[FAIL] %s: %d failure(s)\n", suite_name, g_test_failures);
    return EXIT_FAILURE;
}

#endif /* OPENADIRU_TEST_COMMON_H */
