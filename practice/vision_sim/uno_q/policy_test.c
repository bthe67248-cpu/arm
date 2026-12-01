/* on the UNO Q:  gcc -O2 policy_test.c -o policy_test -lm && ./policy_test */
#include <stdio.h>
#include <time.h>
#include "policy.h"
int main(void) {
    float x[POLICY_IN], y[POLICY_OUT];
    for (int i = 0; i < POLICY_IN; i++) x[i] = sinf(i*0.7f);
    policy(x, y);
    for (int i = 0; i < POLICY_OUT; i++) printf("%.6f ", y[i]);
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    float s = 0;
    for (int n = 0; n < 2000; n++) { x[n % POLICY_IN] += 0.001f; policy(x, y); s += y[0]; }
    clock_gettime(CLOCK_MONOTONIC, &b);
    printf("\n%.1f microseconds per decision (%f)\n", ((b.tv_sec - a.tv_sec)*1e9 + (b.tv_nsec - a.tv_nsec))/2000/1000.0, s);
    return 0;
}
