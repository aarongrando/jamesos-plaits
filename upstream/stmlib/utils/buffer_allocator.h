// Copyright 2014 Emilie Gillet.
//
// Author: Emilie Gillet (emilie.o.gillet@gmail.com)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//

#ifndef STMLIB_UTILS_BUFFER_ALLOCATOR_H_
#define STMLIB_UTILS_BUFFER_ALLOCATOR_H_

#include "stmlib/stmlib.h"

namespace stmlib {

class BufferAllocator {
 public:
  BufferAllocator() : next_(NULL), buffer_(NULL), free_(0), size_(0) { }
  ~BufferAllocator() { }
  
  BufferAllocator(void* buffer, size_t size) {
    Init(buffer, size);
  }
  
  inline void Init(void* buffer, size_t size) {
    buffer_ = static_cast<uint8_t*>(buffer);
    size_ = size;
    Free();
  }

  template<typename T>
  inline T* Allocate() {
    return Allocate<T>(1);
  }
  
  template<typename T>
  inline T* Allocate(size_t size) {
    return static_cast<T*>(AllocateBytes(size, sizeof(T), alignof(T)));
  }

  inline void Free() {
    next_ = buffer_;
    free_ = size_;
  }

  inline size_t free() const { return free_; }

 private:
  // One copy serves every type. Engines only allocate while they initialize.
#if defined(__clang__)
  __attribute__((minsize, noinline))
#elif defined(__GNUC__)
  __attribute__((noinline))
#endif
  void* AllocateBytes(size_t count, size_t item_size, size_t alignment) {
    if (!next_) return NULL;
    const size_t padding = (alignment -
        reinterpret_cast<uintptr_t>(next_) % alignment) % alignment;
    if (padding <= free_ && count <= (free_ - padding) / item_size) {
      const size_t size_bytes = item_size * count;
      next_ += padding;
      void* start = next_;
      next_ += size_bytes;
      free_ -= padding + size_bytes;
      return start;
    } else {
      return NULL;
    }
  }

  uint8_t* next_;
  uint8_t* buffer_;
  size_t free_;
  size_t size_;

  DISALLOW_COPY_AND_ASSIGN(BufferAllocator);
};

}  // namespace stmlib

#endif   // STMLIB_UTILS_BUFFER_ALLOCATOR_H_
