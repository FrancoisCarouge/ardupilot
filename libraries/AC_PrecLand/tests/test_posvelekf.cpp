#include <AP_gtest.h>
#include <AP_Common/AP_Common.h>

#include <AC_PrecLand/AC_PrecLand_config.h>

#if AC_PRECLAND_ENABLED

#include <AC_PrecLand/PosVelEKF.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

using mp_units::si::metre;
using mp_units::si::second;

struct Checkpoint {
    int step;
    float position; // [m]
    float velocity; // [m/s]
    float nis;      // normalized innovation squared of the last fusion
};

// The original filter's estimates over the sequence below, before it was
// typed (upstream PosVelEKF.cpp, GCC 15 and Clang 22 alike, -O0 and -O2).
constexpr Checkpoint golden[] {
    {99, 1.82930803f, -0.805496693f, 0.421573758f},
    {499, 1.39347589f, -0.488126457f, 0.222362563f},
    {999, 0.743598282f, -0.496498734f, 1.23278606f},
};

// The typed filter rounds apart from the original, whose covariance update
// was expanded by hand: within these bounds over this sequence, about 2e-6
// measured.
constexpr float position_tolerance = 1e-5f; // [m]
constexpr float velocity_tolerance = 1e-5f; // [m/s]
constexpr float nis_tolerance = 1e-5f;      // relative

}  // namespace

// A 400 Hz prediction from changes of velocity, a position fused every 20
// predictions: the estimates match the original filter's to rounding.
TEST(PosVelEKF, MatchesTheOriginalFilter)
{
    const PosVelEKF::PositionVariance position_variance{0.01f * metre * metre};
    PosVelEKF ekf;
    ekf.init(2.0f * metre, 0.25f * metre * metre, -0.5f * metre / second, 0.04f * (metre / second) * (metre / second));
    float nis = 0.0f;
    size_t checked = 0;
    for (int k = 0; k < 1000; ++k) {
        const float dvel = 0.01f * static_cast<float>((k % 7) - 3);
        ekf.predict(0.0025f * second, dvel * metre / second, 0.05f * metre / second);
        if (k % 20 == 19) {
            const float z = 2.0f - 0.00125f * static_cast<float>(k) + 0.02f * static_cast<float>((k % 11) - 5);
            nis = ekf.getPosNIS(z * metre, position_variance);
            ekf.fusePos(z * metre, position_variance);
        }
        if (checked < ARRAY_SIZE(golden) && k == golden[checked].step) {
            EXPECT_NEAR(ekf.getPos().numerical_value_in(metre), golden[checked].position, position_tolerance);
            EXPECT_NEAR(ekf.getVel().numerical_value_in(metre / second), golden[checked].velocity, velocity_tolerance);
            EXPECT_NEAR(nis, golden[checked].nis, nis_tolerance * golden[checked].nis);
            checked++;
        }
    }
    EXPECT_EQ(checked, ARRAY_SIZE(golden));
}

#endif  // AC_PRECLAND_ENABLED

AP_GTEST_MAIN()
