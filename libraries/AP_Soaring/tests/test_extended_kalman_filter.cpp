#include <AP_gtest.h>
#include <AP_Common/AP_Common.h>

#include <AP_Soaring/AP_Soaring_config.h>

#if HAL_SOARING_ENABLED

#include <AP_Soaring/ExtendedKalmanFilter.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

using mp_units::si::metre;
using mp_units::si::second;

struct Checkpoint {
    int step;
    float strength; // [m/s]
    float radius;   // [m]
    float x;        // [m]
    float y;        // [m]
};

// The original filter's estimates over the sequence below, before it was
// typed (upstream ExtendedKalmanFilter.cpp, SITL debug build); the typed
// filter computes them within 4 units in the last place.
constexpr Checkpoint golden[] {
    {99, 2.00995064f, 66.8705215f, 33.46521f, -20.5370674f},
    {249, 2.14962912f, 70.5972366f, 38.7724342f, -25.9932041f},
    {499, 2.25870395f, 68.8610687f, 39.4150391f, -26.1975136f},
};

}  // namespace

// An aircraft circling at 50 m around the origin through a thermal of 2.5 m/s
// and 60 m radius at (30, -20) m, its variometer reading with a small error,
// the thermal drifting: the estimates match the original filter's.
TEST(ExtendedKalmanFilter, MatchesTheOriginalFilter)
{
    using State = ExtendedKalmanFilter::State;
    using Covariance = ExtendedKalmanFilter::Covariance;
    using typed_linear_algebra::Element;
    const auto diagonal = [](float strength, float radius, float position) {
        Covariance m{};
        m.at<0, 0>(strength * Element<Covariance, 0, 0>::reference);
        m.at<1, 1>(radius * Element<Covariance, 1, 1>::reference);
        m.at<2, 2>(position * Element<Covariance, 2, 2>::reference);
        m.at<3, 3>(position * Element<Covariance, 3, 3>::reference);
        return m;
    };
    ExtendedKalmanFilter ekf;
    ekf.reset(State{2.0f * metre / second, 80.0f * metre, 10.0f * metre, -5.0f * metre},
              diagonal(0.0049f, 400.0f, 400.0f),
              diagonal(0.001f * 0.001f, 0.03f * 0.03f, 0.03f * 0.03f),
              0.45f * 0.45f * ExtendedKalmanFilter::Variance::reference);
    size_t checked = 0;
    for (int k = 0; k < 500; ++k) {
        const float a = 0.04f * static_cast<float>(k);
        const float px = 50.0f * cosf(a), py = 50.0f * sinf(a);
        const float dx = px - 30.0f, dy = py + 20.0f;
        const float z = 2.5f * expf(-(dx * dx + dy * dy) / (60.0f * 60.0f)) + 0.1f * static_cast<float>((k % 9) - 4) / 4.0f;
        ekf.update(z * metre / second, px * metre, py * metre, 0.01f * metre, -0.005f * metre);
        if (checked < ARRAY_SIZE(golden) && k == golden[checked].step) {
            const Checkpoint &expected = golden[checked];
            EXPECT_FLOAT_EQ(ekf.strength().numerical_value_in(metre / second), expected.strength);
            EXPECT_FLOAT_EQ(ekf.radius().numerical_value_in(metre), expected.radius);
            EXPECT_FLOAT_EQ(ekf.position_x().numerical_value_in(metre), expected.x);
            EXPECT_FLOAT_EQ(ekf.position_y().numerical_value_in(metre), expected.y);
            checked++;
        }
    }
    EXPECT_EQ(checked, ARRAY_SIZE(golden));
}

#endif  // HAL_SOARING_ENABLED

AP_GTEST_MAIN()
