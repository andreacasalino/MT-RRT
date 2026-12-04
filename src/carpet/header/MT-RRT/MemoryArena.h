/**
 * Author:    Andrea Casalino
 * Created:   16.02.2021
 *
 * report any bug to andrecasa91@gmail.com.
 **/

#pragma once

#include <cstring>
#include <span>

namespace mt_rrt {
template <typename T> class MemoryArena {
public:
  MemoryArena(std::size_t chunk_capacity = 1000)
      : chunk_capacity_{chunk_capacity}, head_{Chunk::make(chunk_capacity_)},
        tail_{head_} {}

  ~MemoryArena() {
    for (Chunk *current = head_; current; current = current->next) {
      delete[] current->buffer;
    }
  }

  MemoryArena(const MemoryArena &) = delete;
  MemoryArena &operator=(const MemoryArena &) = delete;

  MemoryArena(MemoryArena &&) = delete;
  MemoryArena &operator=(MemoryArena &&) = delete;

  std::span<const T> push(std::span<const T> to_add) {
    std::size_t residual = chunk_capacity_ - tail_->len;
    if (residual < to_add.size()) {
      auto *next = Chunk::make(chunk_capacity_);
      tail_->next = next;
      tail_ = next;
    }
    std::memcpy(tail_->buffer + tail_->len, to_add.data(),
                sizeof(T) * to_add.size());
    std::span<const T> res{tail_->buffer + tail_->len, to_add.size()};
    tail_->len += to_add.size();
    return res;
  }

private:
  struct Chunk {
    static Chunk *make(std::size_t cap) { return new Chunk{new T[cap]}; }

    T *buffer{nullptr};
    Chunk *next{nullptr};
    std::size_t len{0};
  };

  std::size_t chunk_capacity_;
  Chunk *head_;
  Chunk *tail_;
};
} // namespace mt_rrt
