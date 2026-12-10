// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "V500Raw10.h"

#include <algorithm>
#include <array>
#include <limits>
#include <optional>

namespace v500::camera {

struct Raw10View {
    const uint8_t* data;
    size_t length;
    size_t stride;
    unsigned width;
    unsigned height;
};

struct LumaView {
    const uint8_t* data;
    size_t length;
    size_t stride;
    unsigned width;
    unsigned height;
};

enum class FocusStatus { Idle, Searching, Focused, Failed };

struct FocusUpdate {
    FocusStatus status;
    std::optional<int> position;
};

inline bool validFocusRange(int minimum, int maximum, int step) {
    return minimum >= 0 && maximum <= 1023 && step > 0 && minimum < maximum &&
            (maximum - minimum) / step >= 4;
}

inline std::optional<double> greenContrast(const Raw10View& frame) {
    if (!frame.data || frame.width < 32 || frame.height < 32 || frame.width > 8192 ||
        frame.height > 8192 || frame.width % 4) {
        return std::nullopt;
    }
    const size_t rowBytes = size_t{frame.width} / 4 * 5;
    if (frame.stride < rowBytes || frame.length < rowBytes ||
        frame.height - 1 > (frame.length - rowBytes) / frame.stride) {
        return std::nullopt;
    }

    uint64_t edges = 0;
    uint64_t energy = 0;
    unsigned count = 0;
    const unsigned firstRow = frame.height / 4;
    const unsigned lastRow = frame.height - firstRow;
    const unsigned firstColumn = frame.width / 4;
    const unsigned lastColumn = frame.width - firstColumn;
    for (unsigned y = firstRow; y < lastRow; y += 7) {
        const uint8_t* row = frame.data + size_t{y} * frame.stride;
        const uint8_t* upper = row - 2 * frame.stride;
        const uint8_t* lower = row + 2 * frame.stride;
        unsigned start = firstColumn + (((firstColumn + y) & 1u) == 0);
        for (unsigned x = start; x < lastColumn; x += 8) {
            const int dx = int(bayerSample(row, x + 2)) - int(bayerSample(row, x - 2));
            const int dy = int(bayerSample(lower, x)) - int(bayerSample(upper, x));
            const unsigned level = bayerSample(row, x);
            edges += dx * dx + dy * dy;
            energy += level * level;
            count++;
        }
    }
    if (!count || energy < uint64_t{count} * 64) {
        return std::nullopt;
    }
    return double(edges) / double(energy);
}

inline std::optional<double> lumaContrast(const LumaView& frame) {
    if (!frame.data || frame.width < 32 || frame.height < 32 || frame.width > 8192 ||
        frame.height > 8192 || frame.stride < frame.width || frame.length < frame.width ||
        frame.height - 1 > (frame.length - frame.width) / frame.stride) {
        return std::nullopt;
    }

    uint64_t edges = 0;
    uint64_t energy = 0;
    unsigned count = 0;
    for (unsigned y = frame.height / 4; y < frame.height - frame.height / 4; y += 7) {
        const uint8_t* row = frame.data + size_t{y} * frame.stride;
        const uint8_t* upper = row - 2 * frame.stride;
        const uint8_t* lower = row + 2 * frame.stride;
        for (unsigned x = frame.width / 4; x < frame.width - frame.width / 4; x += 8) {
            const int dx = int(row[x + 2]) - int(row[x - 2]);
            const int dy = int(lower[x]) - int(upper[x]);
            edges += dx * dx + dy * dy;
            energy += unsigned(row[x]) * unsigned(row[x]);
            count++;
        }
    }
    if (!count || energy < uint64_t{count} * 4) return std::nullopt;
    return double(edges) / double(energy);
}

class ContrastAutofocus {
  public:
    static constexpr unsigned kSettleFrames = 3;

    FocusUpdate start(int minimum, int maximum, int step, int current) {
        if (!validFocusRange(minimum, maximum, step)) {
            phase_ = Phase::Idle;
            return {FocusStatus::Failed, std::nullopt};
        }
        minimum_ = minimum;
        step_ = step;
        maximumStep_ = (maximum - minimum) / step;
        initial_ = std::clamp((std::clamp(current, minimum, maximum) - minimum) / step,
                              0, maximumStep_);
        best_ = initial_;
        bestContrast_ = -1.0;
        leastContrast_ = std::numeric_limits<double>::max();
        phase_ = Phase::Coarse;
        count_ = 0;
        for (int i = 0; i < kCoarseSamples; i++) {
            append((maximumStep_ * i + (kCoarseSamples - 1) / 2) / (kCoarseSamples - 1));
        }
        index_ = 0;
        return move(positions_[index_]);
    }

    FocusUpdate advance(const Raw10View& frame) {
        return advanceWithScore([&] { return greenContrast(frame); });
    }

    FocusUpdate advanceLuma(const LumaView& frame) {
        return advanceWithScore([&] { return lumaContrast(frame); });
    }

    FocusUpdate cancel() {
        if (phase_ == Phase::Idle || phase_ == Phase::Settled) {
            phase_ = Phase::Idle;
            return {FocusStatus::Idle, std::nullopt};
        }
        phase_ = Phase::Idle;
        return {FocusStatus::Idle, minimum_ + initial_ * step_};
    }

  private:
    template <typename Score>
    FocusUpdate advanceWithScore(Score&& measure) {
        if (phase_ == Phase::Idle) return {FocusStatus::Idle, std::nullopt};
        if (phase_ == Phase::Settled) return {result_, std::nullopt};
        if (framesUntilMeasure_ > 0) {
            --framesUntilMeasure_;
            return {FocusStatus::Searching, std::nullopt};
        }
        if (phase_ == Phase::Finish) {
            phase_ = Phase::Settled;
            return {result_, std::nullopt};
        }

        auto score = measure();
        if (score) {
            leastContrast_ = std::min(leastContrast_, *score);
            if (*score > bestContrast_) {
                bestContrast_ = *score;
                best_ = positions_[index_];
            }
        }
        if (++index_ < count_) return move(positions_[index_]);

        if (phase_ == Phase::Coarse && bestContrast_ >= kContrastFloor) {
            const int radius = (maximumStep_ + kCoarseSamples - 2) / (kCoarseSamples - 1);
            const int fineStart = std::max(0, best_ - radius);
            const int fineEnd = std::min(maximumStep_, best_ + radius);
            phase_ = Phase::Fine;
            count_ = 0;
            for (int i = 0; i < kFineSamples; i++) {
                const int position = fineStart + ((fineEnd - fineStart) * i) / (kFineSamples - 1);
                if (position != best_) append(position);
            }
            index_ = 0;
            if (count_) return move(positions_[index_]);
        }

        result_ = bestContrast_ >= kContrastFloor && bestContrast_ > leastContrast_ * 1.08
                          ? FocusStatus::Focused : FocusStatus::Failed;
        phase_ = Phase::Finish;
        return move(result_ == FocusStatus::Focused ? best_ : initial_);
    }

    static constexpr int kCoarseSamples = 7;
    static constexpr int kFineSamples = 7;
    static constexpr double kContrastFloor = 0.0001;
    enum class Phase { Idle, Coarse, Fine, Finish, Settled };

    void append(int position) {
        if (count_ && positions_[count_ - 1] == position) return;
        positions_[count_++] = position;
    }

    FocusUpdate move(int position) {
        framesUntilMeasure_ = kSettleFrames;
        return {FocusStatus::Searching, minimum_ + position * step_};
    }

    std::array<int, kCoarseSamples> positions_{};
    Phase phase_ = Phase::Idle;
    FocusStatus result_ = FocusStatus::Idle;
    unsigned count_ = 0;
    unsigned index_ = 0;
    unsigned framesUntilMeasure_ = 0;
    int minimum_ = 0;
    int maximumStep_ = 0;
    int step_ = 1;
    int initial_ = 0;
    int best_ = 0;
    double bestContrast_ = 0;
    double leastContrast_ = 0;
};

}  // namespace v500::camera
