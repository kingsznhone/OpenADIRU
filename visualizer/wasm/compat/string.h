//===-- visualizer/wasm/compat/string.h - Freestanding WASM mem -*- C23 -*-===//
#ifndef OPENADIRU_WASM_STRING_H
#define OPENADIRU_WASM_STRING_H

#include <stddef.h>

void *memcpy(void *dst, const void *src, size_t n);
void *memset(void *dst, int c, size_t n);
int   strncmp(const char *a, const char *b, size_t n);

#endif /* OPENADIRU_WASM_STRING_H */
