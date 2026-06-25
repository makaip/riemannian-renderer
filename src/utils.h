#pragma once

#include <cstdint>

// clang-format off
uint32_t packRGBAasARGB(int r, int g, int b, int a) {
    return (static_cast<uint32_t>(a) << 24) | 
           (static_cast<uint32_t>(r) << 16) | 
           (static_cast<uint32_t>(g) << 8)  | 
           (static_cast<uint32_t>(b));
}
// clang-format on