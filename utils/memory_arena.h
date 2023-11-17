#ifndef MEMORYARENA_H
#define MEMORYARENA_H

// #ifdef __clang__
// #include <experimental/memory_resource>
// #else
// #include <memory_resource>
// #endif

// namespace Vernon {

// #define L1_CACHE_LINE_SIZE 64

// void *allocAligned(size_t size) {
// #if defined(__WIN32__)
//     return _aligned_malloc(size, L1_CACHE_LINE_SIZE);
// #elif defined(__OPENBSD__) || defined(__APPLE__)
//     void *ptr;
//     if (posix_memalign(&ptr, L1_CACHE_LINE_SIZE, size) != 0)
//         ptr = nullptr;
//     return ptr;
// #else
//     return memalign(L1_CACHE_LINE_SIZE, size);
// #endif
// }

// template <typename T> T *allocAligned(size_t count) { return (T *)allocAligned(count * sizeof(T)); }

// class MemoryArena {
// public:
//     MemoryArena(size_t size = (1 << 21)) : current_pos(0), memory_size(size) {
//         mem_bsse = (uint8_t *)malloc(memory_size);
//     }
//     uint8_t *allocate(size_t bytes) {
//         size_t prev_pos = current_pos;
//         bytes = (bytes + 15) & (~15);
//         current_pos += bytes;
//         return (uint8_t *)(mem_bsse + prev_pos);
//     }
//     template <typename T> T *allocate(size_t n = 1, bool constructed = true) {
//         T *ret = (T *)allocate(n * sizeof(T));
//         if (constructed) {
//             for (size_t i = 0; i < n; ++i)
//                 new (&ret[i]) T();
//         }
//         return ret;
//     }
//     ~MemoryArena() { free(mem_bsse); }

// private:
//     size_t current_pos;
//     size_t memory_size;
//     uint8_t *mem_bsse;
// };

//} // namespace Vernon

#endif
