#pragma once

#include <windows.h>
#include <cstddef>

class mag_offset {
public:
    struct Parameters {
        std::size_t size_bytes = 0;
        void* ptr = nullptr;
    };

private:
    HRSRC hResource = nullptr;
    HGLOBAL hMemory = nullptr;
    Parameters p;

public:
    mag_offset(int resource_id, LPCWSTR resource_class);
    ~mag_offset();
};
