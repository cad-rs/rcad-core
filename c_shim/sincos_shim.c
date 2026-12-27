// The glibc `sincos` shim for platforms whose libm lacks it (macOS
// libSystem carries `sin`/`cos` but not the fused form). Thrivima's
// occt-gp declares `extern "C" { fn sincos(...) }` — the bit-identity
// contract is a glibc-target concern; on macOS the separate libm calls
// are the platform's own answers.
#if defined(__wasm__)
// wasm32-unknown-unknown has no libc headers; the target's libm resolves the
// sin/cos calls at link time, so declare them directly.
double sin(double);
double cos(double);
#else
#include <math.h>
#endif

void sincos(double x, double *s, double *c) {
    *s = sin(x);
    *c = cos(x);
}
