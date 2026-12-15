#include <array>
#include <span>
#include <type_traits>
#include <vector>

#include <algorithm>
#include <iterator>
#include <numeric>
#include <stdexcept>

static_assert(std::is_trivially_copyable_v<std::span<int>>);
static_assert(std::is_convertible_v<std::span<int>, std::span<const int>>);
static_assert(!std::is_constructible_v<std::span<int>, std::span<const int>>);
static_assert(std::is_convertible_v<std::array<int, 3>&, std::span<int>>);
static_assert(std::is_convertible_v<const std::array<int, 3>&, std::span<const int>>);
static_assert(!std::is_constructible_v<std::span<int>, const std::array<int, 3>&>);
static_assert(std::is_constructible_v<std::span<const int>, std::array<int, 3>&&>);
static_assert(std::is_constructible_v<std::span<const int>, const std::array<int, 3>&&>);
static_assert(std::is_convertible_v<std::vector<int>&, std::span<int>>);
static_assert(std::is_convertible_v<const std::vector<int>&, std::span<const int>>);
static_assert(!std::is_constructible_v<std::span<int>, const std::vector<int>&>);
static_assert(std::is_constructible_v<std::span<const int>, std::vector<int>&&>);
static_assert(std::is_constructible_v<std::span<const int>, const std::vector<int>&&>);
static_assert(!std::is_constructible_v<std::span<const bool>, std::vector<bool>&>);
static_assert(!std::is_constructible_v<std::span<const bool>, const std::vector<bool>&>);
static_assert(!std::is_constructible_v<std::span<int>, std::array<float, 3>&>);
struct Base {};
struct Derived : Base {};
static_assert(!std::is_constructible_v<std::span<Base>, std::span<Derived>>);
constexpr std::span<int> kEmpty;
static_assert(kEmpty.empty() && kEmpty.size() == 0 && kEmpty.data() == nullptr);
constexpr std::array<int, 2> kValues{3, 4};
constexpr std::span<const int> kView(kValues);
static_assert(kView.size() == 2 && kView[0] == 3 &&
              kView.data() + kView.size() == kValues.data() + 2);

int main() {
  const auto check = [](bool value) {
    if (!value) {
      throw std::runtime_error("std::span contract failed");
    }
  };
  std::array<int, 3> values{3, 1, 2};
  std::span<int> view = values;
  std::sort(std::begin(view), std::end(view));
  check(values[0] == 1 && values[2] == 3);
  for (auto& value : view) {
    value *= 2;
  }
  std::span<const int> readonly = view;
  check(std::accumulate(readonly.begin(), readonly.end(), 0) == 12);
  const std::span<int> mutable_elements = view;
  mutable_elements[0] = 7;
  check(values[0] == 7);
  std::vector<int> dynamic{4, 5, 6};
  view = dynamic;
  check(view.data() == dynamic.data() && view.size() == dynamic.size());
  const std::vector<int>& const_dynamic = dynamic;
  readonly = const_dynamic;
  check(readonly.data() == dynamic.data());
  std::array<int, 0> empty_array{};
  std::vector<int> empty_vector;
  for (std::span<int> empty : {std::span<int>{}, std::span<int>{static_cast<int*>(nullptr), 0},
                               std::span<int>{values.data(), 0}, std::span<int>{empty_array},
                               std::span<int>{empty_vector}}) {
    check(empty.empty() && empty.begin() == empty.end());
  }
}
