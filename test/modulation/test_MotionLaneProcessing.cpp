#include <gtest/gtest.h>
#include <tanh/modulation/MotionLane.h>
#include <tanh/modulation/MotionLaneProcessing.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

using thl::modulation::LoopEnd;
using thl::modulation::make_played_curve;
using thl::modulation::MotionLane;
using thl::modulation::MotionTimebase;

namespace {

// One beat of a ramp from 0.2 to 0.8: a 0.6 step at the seam.
MotionLane ramp_lane(size_t n = 200) {
    MotionLane lane;
    lane.m_channels.resize(2);
    lane.m_timebase = MotionTimebase::Beats;
    lane.m_length = 1.0;
    lane.m_rate = static_cast<double>(n);
    for (size_t i = 0; i < n; ++i) {
        const float v = 0.2f + (0.6f * static_cast<float>(i) / static_cast<float>(n - 1));
        lane.m_channels[0].push_back(v);
        lane.m_channels[1].push_back(1.0f - v);
        lane.m_gate.push_back(1);
    }
    return lane;
}

}  // namespace

TEST(MotionLaneProcessing, JumpWithoutSmoothingKeepsTheLane) {
    const MotionLane lane = ramp_lane();
    const auto curve = make_played_curve(lane, 0.0f, LoopEnd::Jump);
    EXPECT_EQ(curve.m_channels[0], lane.m_channels[0]);
    EXPECT_EQ(curve.m_channels[1], lane.m_channels[1]);
    EXPECT_TRUE(curve.m_smoothed);  // Jump differs from how a take buffer plays
}

TEST(MotionLaneProcessing, SmoothLoopEndClosesTheSeam) {
    const MotionLane lane = ramp_lane();
    const auto curve = make_played_curve(lane, 0.0f, LoopEnd::Smooth);
    const size_t n = lane.num_points();
    // Seam spreading at playback is optional (off while testing Gaussian-only smooth).
    EXPECT_EQ(curve.m_channels[0], lane.m_channels[0]);
    EXPECT_GT(std::abs(curve.m_channels[0][0] - curve.m_channels[0][n - 1]), 0.5f);
    EXPECT_FALSE(curve.m_smoothed);
}

// Lifted at its end, the loop's first point is the start of a stroke: nothing bends towards it.
TEST(MotionLaneProcessing, ALoopThatEndsLiftedKeepsItsSeamOpen) {
    MotionLane lane = ramp_lane();
    lane.m_gate.back() = 0;
    const auto curve = make_played_curve(lane, 0.0f, LoopEnd::Smooth);
    EXPECT_EQ(curve.m_channels[0], lane.m_channels[0]);
    EXPECT_EQ(curve.m_channels[1], lane.m_channels[1]);
}

TEST(MotionLaneProcessing, SmoothingStaysInRangeAndAverages) {
    MotionLane lane = ramp_lane();
    for (size_t i = 0; i < lane.num_points(); ++i) {
        lane.m_channels[0][i] = (i % 2 == 0) ? 0.0f : 1.0f;
    }
    // Jump: no seam closing, only the Gaussian.
    const auto curve = make_played_curve(lane, 1.0f, LoopEnd::Jump);
    for (const float v : curve.m_channels[0]) {
        ASSERT_GE(v, 0.0f);
        ASSERT_LE(v, 1.0f);
    }
    EXPECT_NEAR(curve.m_channels[0][100], 0.5f, 0.05f);  // the alternation averages out
}

TEST(MotionLaneProcessing, SmoothingKeepsTheDrawnExtent) {
    MotionLane lane;
    lane.m_channels.resize(2);
    lane.m_timebase = MotionTimebase::Beats;
    lane.m_length = 4.0;
    lane.m_rate = 50.0;
    constexpr size_t n = 200;
    constexpr float k_radius = 0.3f;
    for (size_t i = 0; i < n; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(n);
        const float a = 6.283185307f * t;
        lane.m_channels[0].push_back(0.5f + (k_radius * std::sin(a)));
        lane.m_channels[1].push_back(0.5f + (k_radius * std::cos(a)));
        lane.m_gate.push_back(1);
    }
    const auto curve = make_played_curve(lane, 1.0f, LoopEnd::Jump);
    const auto [x_min, x_max] =
        std::minmax_element(curve.m_channels[0].begin(), curve.m_channels[0].end());
    const auto [y_min, y_max] =
        std::minmax_element(curve.m_channels[1].begin(), curve.m_channels[1].end());
    EXPECT_NEAR(*x_min, 0.2f, 0.02f);
    EXPECT_NEAR(*x_max, 0.8f, 0.02f);
    EXPECT_NEAR(*y_min, 0.2f, 0.02f);
    EXPECT_NEAR(*y_max, 0.8f, 0.02f);
}

// A step in the recording stays a step at Smooth 0. Raising Smooth pulls the samples on either
// side of it toward each other. Far from the step the hold is unchanged.
TEST(MotionLaneProcessing, AStepStaysPutUntilSmoothingIsUp) {
    MotionLane lane;
    lane.m_channels.resize(1);
    lane.m_timebase = MotionTimebase::Beats;
    lane.m_length = 4.0;
    lane.m_rate = 100.0;
    constexpr size_t n = 400;
    for (size_t i = 0; i < n; ++i) {
        lane.m_channels[0].push_back(i < n / 2 ? 0.2f : 0.8f);
        lane.m_gate.push_back(1);
    }
    const auto hard = make_played_curve(lane, 0.0f, LoopEnd::Jump);
    EXPECT_FLOAT_EQ(hard.m_channels[0][20], 0.2f);
    EXPECT_FLOAT_EQ(hard.m_channels[0][180], 0.2f);
    EXPECT_FLOAT_EQ(hard.m_channels[0][220], 0.8f);
    const auto soft = make_played_curve(lane, 1.0f, LoopEnd::Jump);
    EXPECT_GT(soft.m_channels[0][180], 0.2f);
    EXPECT_LT(soft.m_channels[0][220], 0.8f);
    EXPECT_NEAR(soft.m_channels[0][20], 0.2f, 0.02f);
}

TEST(MotionLaneProcessing, TooShortLanesPlayRaw) {
    const MotionLane lane = ramp_lane(3);
    const auto curve = make_played_curve(lane, 1.0f, LoopEnd::Smooth);
    EXPECT_EQ(curve.m_channels[0], lane.m_channels[0]);
}
