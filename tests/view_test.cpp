#include <romujoco/view.hpp>

#include <algorithm>
#include <iterator>
#include <numeric>
#include <stdexcept>

using romujoco::ArrayView;
static_assert(std::is_trivially_copyable_v<ArrayView<int>>);
static_assert(std::is_convertible_v<ArrayView<int>, ArrayView<const int>>);
static_assert(!std::is_constructible_v<ArrayView<int>, ArrayView<const int>>);
static_assert(std::is_convertible_v<std::array<int, 3>&, ArrayView<int>>);
static_assert(std::is_convertible_v<const std::array<int, 3>&, ArrayView<const int>>);
static_assert(!std::is_constructible_v<ArrayView<int>, const std::array<int, 3>&>);
static_assert(!std::is_constructible_v<ArrayView<const int>, std::array<int, 3>&&>);
static_assert(!std::is_constructible_v<ArrayView<const int>, const std::array<int, 3>&&>);
static_assert(std::is_convertible_v<std::vector<int>&, ArrayView<int>>);
static_assert(std::is_convertible_v<const std::vector<int>&, ArrayView<const int>>);
static_assert(!std::is_constructible_v<ArrayView<int>, const std::vector<int>&>);
static_assert(!std::is_constructible_v<ArrayView<const int>, std::vector<int>&&>);
static_assert(!std::is_constructible_v<ArrayView<const int>, const std::vector<int>&&>);
static_assert(!std::is_constructible_v<ArrayView<const bool>, std::vector<bool>&>);
static_assert(!std::is_constructible_v<ArrayView<const bool>, const std::vector<bool>&>);
static_assert(!std::is_constructible_v<ArrayView<int>, std::array<float, 3>&>);
struct Base {};
struct Derived : Base {};
static_assert(!std::is_constructible_v<ArrayView<Base>, ArrayView<Derived>>);
constexpr ArrayView<int> kEmpty;
static_assert(kEmpty.empty() && kEmpty.size() == 0 && kEmpty.begin() == nullptr && kEmpty.end() == nullptr);
constexpr std::array<int, 2> kValues{3, 4};
constexpr ArrayView<const int> kView(kValues);
static_assert(kView.size() == 2 && kView[0] == 3 && kView.end() == kValues.data() + 2);

int main() {
  const auto check = [](bool value) {
    if (!value) throw std::runtime_error("ArrayView contract failed");
  };
  std::array<int, 3> values{3, 1, 2};
  ArrayView<int> view = values;
  std::sort(std::begin(view), std::end(view));
  check(values[0] == 1 && values[2] == 3);
  for (auto& value : view) value *= 2;
  ArrayView<const int> readonly = view;
  check(std::accumulate(readonly.begin(), readonly.end(), 0) == 12);
  const ArrayView<int> mutable_elements = view;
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
  for (ArrayView<int> empty : {ArrayView<int>{}, ArrayView<int>{nullptr, 0},
                              ArrayView<int>{values.data(), 0}, ArrayView<int>{empty_array},
                              ArrayView<int>{empty_vector}}) {
    check(empty.empty() && empty.begin() == empty.end());
  }
}
