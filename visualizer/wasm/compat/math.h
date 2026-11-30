//===-- visualizer/wasm/compat/math.h - Freestanding WASM math --*- C23 -*-===//
#ifndef OPENADIRU_WASM_MATH_H
#define OPENADIRU_WASM_MATH_H

#define NAN      __builtin_nan("")
#define INFINITY __builtin_inf()

static inline bool isfinite(double x) {
    return __builtin_isfinite(x);
}

__attribute__((import_module("env"), import_name("sin")))   double sin(double x);
__attribute__((import_module("env"), import_name("cos")))   double cos(double x);
__attribute__((import_module("env"), import_name("tan")))   double tan(double x);
__attribute__((import_module("env"), import_name("asin")))  double asin(double x);
__attribute__((import_module("env"), import_name("atan2"))) double atan2(double y, double x);
__attribute__((import_module("env"), import_name("pow")))   double pow(double x, double y);
__attribute__((import_module("env"), import_name("log")))   double log(double x);

static inline double fabs(double x)  { return __builtin_fabs(x); }
static inline double sqrt(double x)  { return __builtin_sqrt(x); }
static inline double floor(double x) { return __builtin_floor(x); }
static inline double trunc(double x) { return __builtin_trunc(x); }

static inline double fmod(double x, double y) {
    return x - trunc(x / y) * y;
}

static inline double hypot(double x, double y) {
    x = fabs(x);
    y = fabs(y);
    if (x < y) { double t = x; x = y; y = t; }
    if (x == 0.0) return 0.0;
    double r = y / x;
    return x * sqrt(1.0 + r * r);
}

#endif /* OPENADIRU_WASM_MATH_H */
