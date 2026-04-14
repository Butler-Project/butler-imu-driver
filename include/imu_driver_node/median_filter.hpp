#pragma once

#include <algorithm>
#include <array>

template <size_t WindowSize = 3> class MedianFilter {
public:
  void push(float value) {
    buffer_[index_] = value;
    index_ = (index_ + 1) % WindowSize;
    if (count_ < WindowSize) {
      count_++;
    }
  }

  float get() const {
    if (count_ == 0)
      return 0.0f;

    // Copy valid elements to a temporary buffer for sorting
    std::array<float, WindowSize> sorted;
    std::copy(buffer_.begin(), buffer_.begin() + count_, sorted.begin());

    // Partial sort to find the median
    size_t n = count_ / 2;
    std::nth_element(sorted.begin(), sorted.begin() + n,
                     sorted.begin() + count_);

    if (count_ % 2 != 0) {
      return sorted[n];
    } else {
      return sorted[n];
    }
  }

  // Helper to push and get in one step
  float process(float value) {
    push(value);
    return get();
  }

private:
  std::array<float, WindowSize> buffer_;
  size_t index_ = 0;
  size_t count_ = 0;
};
