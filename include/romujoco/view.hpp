#pragma once

#include <array>
#include <cassert>
#include <cstddef>
#include <type_traits>
#include <vector>

namespace romujoco {

// Borrowed contiguous storage. Constness applies to elements, as with span.
// The caller keeps the storage alive and does not invalidate its addresses.
template <class T>
class ArrayView {
 public:
  constexpr ArrayView() noexcept = default;
  constexpr ArrayView(T* data, std::size_t size) noexcept : data_(data), size_(size) {
    assert(data || size == 0);
  }

  template <class U, std::enable_if_t<std::is_convertible_v<U (*)[], T (*)[]>, int> = 0>
  constexpr ArrayView(ArrayView<U> other) noexcept : ArrayView(other.data(), other.size()) {}

  template <class U, std::size_t N,
            std::enable_if_t<std::is_convertible_v<U (*)[], T (*)[]>, int> = 0>
  constexpr ArrayView(std::array<U, N>& values) noexcept : ArrayView(values.data(), N) {}

  template <class U, std::size_t N,
            std::enable_if_t<std::is_convertible_v<const U (*)[], T (*)[]>, int> = 0>
  constexpr ArrayView(const std::array<U, N>& values) noexcept : ArrayView(values.data(), N) {}

  template <class U, std::size_t N>
  ArrayView(std::array<U, N>&&) = delete;
  template <class U, std::size_t N>
  ArrayView(const std::array<U, N>&&) = delete;

  template <class U, class A,
            std::enable_if_t<!std::is_same_v<U, bool> && std::is_convertible_v<U (*)[], T (*)[]>,
                             int> = 0>
  ArrayView(std::vector<U, A>& values) noexcept : ArrayView(values.data(), values.size()) {}

  template <class U, class A,
            std::enable_if_t<
                !std::is_same_v<U, bool> && std::is_convertible_v<const U (*)[], T (*)[]>, int> = 0>
  ArrayView(const std::vector<U, A>& values) noexcept : ArrayView(values.data(), values.size()) {}

  template <class U, class A>
  ArrayView(std::vector<U, A>&&) = delete;
  template <class U, class A>
  ArrayView(const std::vector<U, A>&&) = delete;

  constexpr T* data() const noexcept { return data_; }
  constexpr std::size_t size() const noexcept { return size_; }
  constexpr bool empty() const noexcept { return size_ == 0; }
  constexpr T& operator[](std::size_t index) const noexcept {
    assert(index < size_);
    return data_[index];
  }
  constexpr T* begin() const noexcept { return data_; }
  constexpr T* end() const noexcept { return size_ ? data_ + size_ : data_; }

 private:
  T* data_ = nullptr;
  std::size_t size_ = 0;
};

}  // namespace romujoco
