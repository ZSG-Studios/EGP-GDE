#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>

static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define CHECK(cond, msg)                                                                   \
	do {                                                                                   \
		if (!(cond)) {                                                                     \
			std::fprintf(stderr, "FAIL [%s:%d]: %s (%s)\n", __FILE__, __LINE__, msg, #cond); \
			g_tests_failed++;                                                              \
			return;                                                                        \
		}                                                                                  \
	} while (0)

#define CHECK_NEAR(actual, expected, eps, msg)                                                                   \
	do {                                                                                                         \
		double _a = static_cast<double>(actual);                                                                 \
		double _e = static_cast<double>(expected);                                                               \
		if (std::fabs(_a - _e) > static_cast<double>(eps)) {                                                     \
			std::fprintf(stderr, "FAIL [%s:%d]: %s (got %.6f, expected %.6f, eps %.6f)\n",                       \
					__FILE__, __LINE__, msg, _a, _e, static_cast<double>(eps));                                  \
			g_tests_failed++;                                                                                    \
			return;                                                                                              \
		}                                                                                                        \
	} while (0)

#define RUN_TEST(fn)                                    \
	do {                                                \
		int _before = g_tests_failed;                   \
		fn();                                           \
		if (g_tests_failed == _before) {                \
			g_tests_passed++;                           \
			std::printf("PASS: %s\n", #fn);             \
		} else {                                        \
			std::printf("FAIL: %s\n", #fn);             \
		}                                               \
	} while (0)

#define TEST_SUMMARY(suite_name)                                                        \
	do {                                                                                \
		std::printf("[%s] %d passed, %d failed\n", suite_name, g_tests_passed, g_tests_failed); \
		return g_tests_failed == 0 ? 0 : 1;                                             \
	} while (0)
