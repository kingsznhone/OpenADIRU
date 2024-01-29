#include "mag_offset.h"

mag_offset::mag_offset(int resource_id, LPCWSTR resource_class) {
    hResource = FindResource(nullptr, MAKEINTRESOURCEW(resource_id), resource_class);
    hMemory = LoadResource(nullptr, hResource);
    p.size_bytes = SizeofResource(nullptr, hResource);
    p.ptr = LockResource(hMemory);
}

mag_offset::~mag_offset() {
    // Add any cleanup code if needed
    // For example, if you need to release resources or unlock memory
    // ReleaseResource(hMemory);
}
