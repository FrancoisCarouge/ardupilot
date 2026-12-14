#include <AP_gtest.h>
#include <AP_Common/AP_Common.h>

#include <AP_Airspeed/AP_Airspeed_config.h>

#if AP_AIRSPEED_AUTOCAL_ENABLE

#include <AP_Airspeed/AP_Airspeed.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

namespace {

struct Checkpoint {
    int step;
    float scale;
    Vector3f state;     // wind north, east [m/s], airspeed scale
    Vector3f variances; // [m²/s²], [m²/s²], [1]
};

// The original filter's estimates over the sequence below, before it was
// typed (upstream Airspeed_Calibration.cpp, SITL debug build).
const Checkpoint golden[] {
    {99, 0.71274668f, {3.83375907f, -1.50956321f, 0.71274668f}, {0.353087157f, 0.167952552f, 4.79726659e-05f}},
    {299, 0.735967457f, {2.87791848f, -2.32109642f, 0.735967457f}, {0.316755831f, 0.214548141f, 8.67066628e-05f}},
    {599, 0.747622967f, {3.04988456f, -1.9709208f, 0.747622967f}, {0.358827174f, 0.169540733f, 9.36901924e-05f}},
};

// The typed filter rounds apart from the original: the wind by about 1.5e-6
// m/s over this sequence, the scale and the variances not at all. The test
// bounds them at 1e-5, relative.
constexpr float tolerance = 1e-5f;

void expect_near(float actual, float expected)
{
    EXPECT_NEAR(actual, expected, tolerance * fabsf(expected));
}

}  // namespace

// A vehicle circling at 15 m/s in a wind of (3, -2) m/s, its airspeed
// sensor reading 0.75 of the true airspeed, with a small error: the scale,
// the wind, and their variances match the original filter's to rounding.
TEST(AirspeedCalibration, MatchesTheOriginalFilter)
{
    Airspeed_Calibration cal;
    cal.init(1.9936f);
    size_t checked = 0;
    for (int k = 0; k < 600; ++k) {
        const float a = 0.05f * static_cast<float>(k);
        const Vector3f vg{15.0f * cosf(a) + 3.0f, 15.0f * sinf(a) - 2.0f, 0.5f * sinf(0.3f * a)};
        const float tas = norm(vg.x - 3.0f, vg.y + 2.0f, vg.z);
        const float airspeed = 0.75f * tas + 0.05f * static_cast<float>((k % 13) - 6) / 6.0f;
        const float scale = cal.update(airspeed, vg, 25);
        if (checked < ARRAY_SIZE(golden) && k == golden[checked].step) {
            const Checkpoint &expected = golden[checked];
            const Vector3f state = cal.get_state();
            const Vector3f variances = cal.get_variances();
            expect_near(scale, expected.scale);
            expect_near(state.x, expected.state.x);
            expect_near(state.y, expected.state.y);
            expect_near(state.z, expected.state.z);
            expect_near(variances.x, expected.variances.x);
            expect_near(variances.y, expected.variances.y);
            expect_near(variances.z, expected.variances.z);
            checked++;
        }
    }
    EXPECT_EQ(checked, ARRAY_SIZE(golden));
}

#endif  // AP_AIRSPEED_AUTOCAL_ENABLE

AP_GTEST_MAIN()
