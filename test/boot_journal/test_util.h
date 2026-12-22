#ifndef BOOT_JOURNAL_TEST_UTIL_H
#define BOOT_JOURNAL_TEST_UTIL_H

#include <stdbool.h>
#include <stdio.h>

extern int test_failures;
extern int test_skipped;
/* Set by the runner profile: false for Quick, true for the exhaustive Campaign. */
extern bool g_exhaustive;

#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                  \
      test_failures++;                                                       \
    }                                                                        \
  } while (0)

#define CHECK_EQ(actual, expected)                                           \
  do {                                                                       \
    long long a_ = (long long)(actual);                                       \
    long long e_ = (long long)(expected);                                     \
    if (a_ != e_) {                                                          \
      printf("FAIL %s:%d: %s == %s (got %lld, want %lld)\n", __FILE__,        \
             __LINE__, #actual, #expected, a_, e_);                           \
      test_failures++;                                                       \
    }                                                                        \
  } while (0)

#endif /* BOOT_JOURNAL_TEST_UTIL_H */
