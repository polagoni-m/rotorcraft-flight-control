/* test_main.c - runs all FCS unit tests and prints a summary. */
#include <string.h>
#include "unit.h"

int g_checks = 0;
int g_failures = 0;
int g_test_failed = 0;

void nominal_inputs(fcs_in_t *in)
{
    uint32_t k;
    uint32_t j;
    memset(in, 0, sizeof(*in));
    for (k = 0u; k < FCS_NLANE; k++) {
        for (j = 0u; j < 3u; j++) {
            in->gyro[k][j] = 0.0f;
            in->att[k][j] = 0.0f;
        }
        in->att[k][1] = 0.07f;          /* hover trim pitch attitude */
        in->ahrs_valid[k] = 1u;
        in->ias[k] = 1.0f;
        in->alt[k] = 30.0f;
        in->hdot[k] = 0.0f;
        in->adc_valid[k] = 1u;
    }
    in->nav_valid = 1u;
    in->bit_ok = 1u;
    in->mode_req = FCS_MODE_ACAH;
}

void run_frames(fcs_t *s, const fcs_in_t *in, fcs_out_t *out, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        fcs_step(s, in, out);
    }
}

/* power up, pass BIT and engage in `mode` (requested) */
void engage_to(fcs_t *s, fcs_in_t *in, fcs_out_t *out, uint8_t mode)
{
    fcs_init(s);
    in->mode_req = mode;
    in->engage_req = 0u;
    run_frames(s, in, out, 52);
    in->engage_req = 1u;
    run_frames(s, in, out, 1);
}

static int run_suite(const char *name, const test_case_t *t)
{
    int n = 0;
    printf("[%s]\n", name);
    while (t->fn != NULL) {
        g_test_failed = 0;
        t->fn();
        printf("  %s %s\n", (g_test_failed != 0) ? "FAIL" : "PASS", t->id);
        n++;
        t++;
    }
    return n;
}

int main(void)
{
    int n = 0;
    n += run_suite("voter", VOTER_TESTS);
    n += run_suite("filters", FILTER_TESTS);
    n += run_suite("modes", MODE_TESTS);
    n += run_suite("law", LAW_TESTS);
    printf("%d tests, %d checks, %d failures\n", n, g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
