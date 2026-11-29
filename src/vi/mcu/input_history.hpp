// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "mcu/epoch.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace blofeld::vi::mcu {
class InputHistory {
public:
  using Values = std::array<std::uint64_t, static_cast<std::size_t>(Epoch::Signal::count)>;

  explicit InputHistory(const std::span<Epoch::Read> storage,
                        const Values initial = {},
                        const std::size_t reserve = 0) noexcept
      : storage_(storage), baseline_(initial), current_(initial), reserve_(reserve) {
    if (storage.size() <= reserve) { error_ = Epoch::Error::exhausted; }
  }

  [[nodiscard]] bool write(Epoch::Read change) noexcept {
    if (error_ != Epoch::Error::none) { return false; }
    if (change.ticks < origin_ || change.ticks < source_ || change.signal >= Epoch::Signal::count) {
      return fail(Epoch::Error::time);
    }
    source_ = change.ticks;
    auto &current = current_[static_cast<std::size_t>(change.signal)];
    change.value = (current & ~change.mask) | (change.value & change.mask);
    if (change.value == current) { return true; }
    if (size_ == storage_.size()) { return fail(Epoch::Error::exhausted); }
    current = change.value;
    storage_[(first_ + size_) % storage_.size()] = change;
    ++size_;
    return true;
  }

  [[nodiscard]] std::optional<std::uint64_t> at(const std::uint64_t ticks,
                                                const Epoch::Signal signal) const noexcept {
    if (error_ != Epoch::Error::none || ticks < origin_ || signal >= Epoch::Signal::count) {
      return {};
    }
    const auto selected = static_cast<std::size_t>(signal);
    if (ticks >= source_) { return current_[selected]; }
    auto value = baseline_[selected];
    for (std::size_t index = 0; index < size_; ++index) {
      const auto &change = storage_[(first_ + index) % storage_.size()];
      if (change.ticks > ticks) { break; }
      if (change.signal == signal) { value = change.value; }
    }
    return value;
  }

  [[nodiscard]] bool retire(const std::uint64_t ticks) noexcept {
    if (error_ != Epoch::Error::none) { return false; }
    if (ticks < origin_) { return fail(Epoch::Error::time); }
    while (size_ != 0 && storage_[first_].ticks <= ticks) {
      const auto &change = storage_[first_];
      const auto signal = static_cast<std::size_t>(change.signal);
      baseline_[signal] = change.value;
      if (change.value != 0) { raised_[signal] = change.ticks; }
      first_ = (first_ + 1) % storage_.size();
      --size_;
    }
    origin_ = ticks;
    return true;
  }

  [[nodiscard]] bool raised(const Epoch::Signal signal,
                            const std::uint64_t since,
                            const std::uint64_t through) const noexcept {
    if (signal >= Epoch::Signal::count) { return false; }
    const auto &retained = raised_[static_cast<std::size_t>(signal)];
    if (retained && *retained > since && *retained <= through) { return true; }
    for (std::size_t index = 0; index < size_; ++index) {
      const auto &change = storage_[(first_ + index) % storage_.size()];
      if (change.ticks > through) { break; }
      if (change.ticks > since && change.signal == signal && change.value != 0) { return true; }
    }
    return false;
  }

  [[nodiscard]] std::optional<std::uint64_t> next_irq(const std::uint64_t after) const noexcept {
    for (std::size_t index = 0; index < size_; ++index) {
      const auto &change = storage_[(first_ + index) % storage_.size()];
      if (change.ticks > after && change.value != 0 &&
          (change.signal == Epoch::Signal::interrupt || change.signal == Epoch::Signal::announce)) {
        return change.ticks;
      }
    }
    return {};
  }

  [[nodiscard]] bool yield() const noexcept { return storage_.size() - size_ <= reserve_; }

  [[nodiscard]] Epoch::Error error() const noexcept { return error_; }

  [[nodiscard]] std::uint64_t last_input() const noexcept { return source_; }

private:
  bool fail(const Epoch::Error error) noexcept {
    if (error_ == Epoch::Error::none) { error_ = error; }
    return false;
  }

  std::span<Epoch::Read> storage_;
  Values baseline_, current_;
  std::array<std::optional<std::uint64_t>, static_cast<std::size_t>(Epoch::Signal::count)>
      raised_{};
  std::size_t reserve_, first_ = 0, size_ = 0;
  std::uint64_t origin_ = 0, source_ = 0;
  Epoch::Error error_ = Epoch::Error::none;
};
}
