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
// TODO is not an ObjectPool as new chunks are keep allocated. It is not
// preallocated in advance ... change name
template <typename T> class ObjectPool {
public:
  ObjectPool(std::size_t chunk_capacity = 1000)
      : chunk_capacity_{chunk_capacity}, head_{Chunk::make(chunk_capacity_)},
        tail_{head_} {}

  ~ObjectPool() {
    for (Chunk *current = head_; current; current = current->next) {
      delete[] current->buffer;
    }
  }

  ObjectPool(const ObjectPool &) = delete;
  ObjectPool &operator=(const ObjectPool &) = delete;

  ObjectPool(ObjectPool &&) = delete;
  ObjectPool &operator=(ObjectPool &&) = delete;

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
    static Chunk *make(std::size_t cap) {
      return new Chunk{.buffer = new T[cap], .len = 0};
    }

    Chunk *next{nullptr};
    T *buffer{nullptr};
    std::size_t len;
  };

  std::size_t chunk_capacity_;
  Chunk *head_;
  Chunk *tail_;
};
} // namespace mt_rrt
