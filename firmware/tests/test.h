/* Minimal unit-test helpers: no dependencies, works on host and target. */
#ifndef TEST_H
#define TEST_H
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond) do { g_checks++; if (!(cond)) { g_fail++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) do { g_checks++; double _a = (double)(a), _b = (double)(b); \
    if (fabs(_a - _b) > (tol)) { g_fail++; \
    printf("  FAIL %s:%d: %s = %.6g, expected %.6g +- %.3g\n", __FILE__, __LINE__, #a, _a, _b, (double)(tol)); } } while (0)
#define RUN(fn) do { printf("- %s\n", #fn); fn(); } while (0)
#define TEST_MAIN_END() do { printf("%d checks, %d failures\n", g_checks, g_fail); \
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS; } while (0)

#endif
