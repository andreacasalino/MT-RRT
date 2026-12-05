/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <cstring>
#include <list>
#include <span>

namespace mt_rrt {
template <typename T> class MemoryArena {
public:
  MemoryArena(std::size_t chunk_capacity = 1000) // is default 1000 ok?
      : chunk_capacity_{chunk_capacity} {
    chunks_.emplace_back(chunk_capacity_);
  }

  MemoryArena(const MemoryArena &) = delete;
  MemoryArena &operator=(const MemoryArena &) = delete;

  MemoryArena(MemoryArena &&) = delete;
  MemoryArena &operator=(MemoryArena &&) = delete;

  std::span<const T> push(std::span<const T> to_add) {
    Chunk *tail = &chunks_.back();
    std::size_t residual = chunk_capacity_ - tail->len;
    if (residual < to_add.size()) {
      tail = &chunks_.emplace_back(chunk_capacity_);
    }
    return tail->push(to_add);
  }

private:
  struct Chunk {
    Chunk(std::size_t cap) : buffer{new T[cap]}, len{0} {}

    ~Chunk() { delete[] buffer; }

    std::span<const T> push(std::span<const T> to_add) {
      std::memcpy(buffer + len, to_add.data(), sizeof(T) * to_add.size());
      std::span<const T> res{buffer + len, to_add.size()};
      len += to_add.size();
      return res;
    }

    T *buffer{nullptr};
    std::size_t len{0};
  };

  std::size_t chunk_capacity_;
  std::list<Chunk> chunks_;
};
} // namespace mt_rrt
