/*
 * unit.h - minimal test harness for the FCS requirements-based tests.
 *
 * Every test function carries two comment tags read by scripts/trace.py:
 *   @verifies <requirement ids>     requirements the test verifies
 *   @kind normal|robustness         normal-range or robustness test case
 */
#ifndef UNIT_H
#define UNIT_H

#include <math.h>
#include <stdio.h>
#include "fcs.h"
#include "fcs_internal.h"

extern int g_checks;
extern int g_failures;
extern int g_test_failed;

#define CHECK(c)                                                                 \
    do {                                                                         \
        g_checks++;                                                              \
        if (!(c)) {                                                              \
            g_failures++;                                                        \
            g_test_failed = 1;                                                   \
            printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);              \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (double)(tol))

typedef void (*test_fn_t)(void);
typedef struct {
    const char *id;
    test_fn_t fn;
} test_case_t;

/* shared fixtures (test_main.c) */
void   nominal_inputs(fcs_in_t *in);
void   run_frames(fcs_t *s, const fcs_in_t *in, fcs_out_t *out, int n);
void   engage_to(fcs_t *s, fcs_in_t *in, fcs_out_t *out, uint8_t mode);

extern const test_case_t VOTER_TESTS[];
extern const test_case_t FILTER_TESTS[];
extern const test_case_t MODE_TESTS[];
extern const test_case_t LAW_TESTS[];

#endif
