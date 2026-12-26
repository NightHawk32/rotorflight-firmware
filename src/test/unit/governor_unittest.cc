/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "config/config.h"
#include "drivers/time.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "build/debug.h"
#include "flight/governor.h"
#include "flight/mixer.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"
}

namespace {
struct {
    float throttle;
    float yaw;
    float collective;
    bool throttleOff;
    bool bypass;
    bool suspend;
    bool airborne;
    float rpm;
    float tailDemand;
    float yawSetpoint;
    timeMs_t now;
} input;
}

// Only external inputs are stubbed. Governor state, TTA, filters and slew
// limiting are all supplied by the production C implementation.
extern "C" {
uint8_t armingFlags;
pidProfile_t *currentPidProfile;
gyro_t gyro;

float getThrottle(void) { return input.throttle; }
bool isThrottleOff(void) { return input.throttleOff; }
float getRcDeflection(int axis) { return axis == COLLECTIVE ? input.collective : 0; }
float mixerGetInput(uint8_t index) { return index == MIXER_IN_STABILIZED_YAW ? input.yaw : 0; }
float getCyclicDeflection(void) { return 0; }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { return (boxId == BOXGOVBYPASS && input.bypass) || (boxId == BOXGOVSUSPEND && input.suspend); }
uint8_t getMotorCount(void) { return 1; }
float getMainGearRatio(void) { return 0.1f; }
float getMotorRawRPMf(uint8_t) { return input.rpm; }
bool isAirborne(void) { return input.airborne; }
float getTailMotorFloor(void) { return 0.05f; }
float getTailMotorDemand(void) { return input.tailDemand; }
bool isMotorFastRpmSourceActive(uint8_t) { return true; }
timeMs_t millis(void) { return input.now; }
float pidGetDT(void) { return 0.001f; }
float getSetpoint(int axis) { return axis == FD_YAW ? input.yawSetpoint : 0; }
float getMaxSetpoint(int) { return 400; }
void setArmingDisabled(armingDisableFlags_e) {}
uint8_t getBatteryVoltageSource(void) { return VOLTAGE_METER_ADC; }
uint8_t getBatteryCellCount(void) { return 6; }
const voltageMeter_t *getBatteryVoltageMeter(void)
{
    static const voltageMeter_t meter = { .sample = 22200 };
    return &meter;
}
}

class GovernorDirectTest : public ::testing::Test {
protected:
    pidProfile_t profile;

    void SetUp() override
    {
        input = {};
        input.throttleOff = true;
        input.rpm = 20000;
        input.now = 1000;
        armingFlags = 0;
        gyro = {};
        gyro.targetRateHz = 1000;
        gyro.targetLooptime = 1000;
        pgResetAll();
        profile = {};
        currentPidProfile = &profile;

        auto *config = governorConfigMutable();
        config->gov_mode = GOV_MODE_DIRECT;
        config->gov_throttle_type = GOV_THROTTLE_NORMAL;
        config->gov_handover_throttle = 25;
        config->gov_idle_throttle = 0;
        config->gov_auto_throttle = 0;
        config->gov_startup_time = 0;
        config->gov_spoolup_time = 0;
        config->gov_tracking_time = 0;
        config->gov_recovery_time = 0;
        config->gov_spooldown_time = 0;
        config->gov_tta_filter = 0;
        mixerConfigMutable()->main_rotor_dir = DIR_CW;
        profile.governor.headspeed = 2000;
        profile.governor.min_throttle = 10;
        profile.governor.max_throttle = 100;
        profile.governor.tta_gain = 125;
        profile.governor.tta_limit = 50;
    }

    void Update()
    {
        ++input.now;
        governorUpdate();
    }

    void InitDisarmed()
    {
        armingFlags = 0;
        governorInit(&profile);
        // Init alone does not clear static throttle output and slew history.
        Update();
        ASSERT_EQ(GOV_STATE_THROTTLE_OFF, getGovernorState());
        ASSERT_FLOAT_EQ(0, getGovernorOutput());
    }

    void EnterActive(float throttle = 0.30f)
    {
        ASSERT_NO_FATAL_FAILURE(InitDisarmed());
        input.throttle = throttle;
        input.throttleOff = false;
        input.yaw = 0;
        armingFlags = ARMED;
        for (int i = 0; i < 16 && getGovernorState() != GOV_STATE_ACTIVE; ++i) {
            Update();
        }
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        // TTA is calculated before the state transition: settle in ACTIVE.
        Update();
    }

    void ExpectActiveOutput(float output, float assist)
    {
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        EXPECT_NEAR(assist, getTTAIncrease(), 1e-6f);
        EXPECT_NEAR(output, getGovernorOutput(), 1e-6f);
    }
};

TEST_F(GovernorDirectTest, EnabledZeroAssistPreservesThrottle)
{
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, DisabledAssistPreservesThrottle)
{
    for (bool disableGain : {true, false}) {
        SCOPED_TRACE(disableGain ? "zero gain" : "zero limit");
        profile.governor.tta_gain = disableGain ? 0 : 125;
        profile.governor.tta_limit = disableGain ? 50 : 0;
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = 0.10f;
        Update();
        ExpectActiveOutput(0.30f, 0);
    }
}

TEST_F(GovernorDirectTest, PositiveAssistIsProportional)
{
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.33f, 0.10f);
}

TEST_F(GovernorDirectTest, AssistDirectionIsRespected)
{
    for (const auto direction : {DIR_CW, DIR_CCW}) {
        SCOPED_TRACE(direction);
        mixerConfigMutable()->main_rotor_dir = direction;
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = direction == DIR_CW ? 0.10f : -0.10f;
        Update();
        ExpectActiveOutput(0.33f, 0.10f);
        input.yaw = -input.yaw;
        Update();
        ExpectActiveOutput(0.30f, 0);
    }
}

TEST_F(GovernorDirectTest, AssistRespectsConfiguredLimit)
{
    profile.governor.tta_limit = 20;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.50f;
    Update();
    ExpectActiveOutput(0.36f, 0.20f);
}

TEST_F(GovernorDirectTest, MinimumIsAppliedBeforeAssist)
{
    profile.governor.min_throttle = 40;
    ASSERT_NO_FATAL_FAILURE(EnterActive(0.50f));
    input.throttle = 0.30f;
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.44f, 0.10f);
}

TEST_F(GovernorDirectTest, OutputRespectsMaximum)
{
    // Saturated outputs check protection; the unsaturated tests above catch
    // the doubled baseline, which can otherwise be hidden by this ceiling.
    const struct {
        uint8_t maximum;
        float yaw;
        float output;
    } cases[] = {{80, 0.10f, 0.80f}, {100, 0.50f, 1.00f}};

    for (const auto &test : cases) {
        SCOPED_TRACE(test.maximum);
        profile.governor.max_throttle = test.maximum;
        ASSERT_NO_FATAL_FAILURE(EnterActive(0.75f));
        input.yaw = test.yaw;
        Update();
        ExpectActiveOutput(test.output, test.yaw);
    }
}

TEST_F(GovernorDirectTest, SlewIsAppliedBeforeAssist)
{
    governorConfigMutable()->gov_tracking_time = 1;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    input.yaw = 0.10f;
    Update();
    ExpectActiveOutput(0.330f, 0.10f);

    // At 1 kHz and tracking time 1, the baseline moves 0.01 per update.
    input.throttle = 0.50f;
    Update();
    ExpectActiveOutput(0.341f, 0.10f);
    Update();
    ExpectActiveOutput(0.352f, 0.10f);
    input.throttle = 0.30f;
    Update();
    ExpectActiveOutput(0.341f, 0.10f);
    Update();
    ExpectActiveOutput(0.330f, 0.10f);
}

TEST_F(GovernorDirectTest, AssistDoesNotAccumulateIntoSlew)
{
    governorConfigMutable()->gov_tracking_time = 1;
    ASSERT_NO_FATAL_FAILURE(EnterActive());
    ExpectActiveOutput(0.30f, 0);
    input.yaw = 0.20f;
    for (int i = 0; i < 5; ++i) {
        SCOPED_TRACE(i);
        Update();
        ExpectActiveOutput(0.36f, 0.20f);
    }
    input.yaw = 0;
    Update();
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, DisarmAndThrottleOffRemainEffective)
{
    for (bool disarm : {true, false}) {
        SCOPED_TRACE(disarm ? "disarm" : "throttle off");
        ASSERT_NO_FATAL_FAILURE(EnterActive());
        input.yaw = 0.20f;
        Update();
        ExpectActiveOutput(0.36f, 0.20f);
        if (disarm) {
            armingFlags = 0;
        } else {
            input.throttle = 0;
            input.throttleOff = true;
        }
        Update();
        EXPECT_EQ(disarm ? GOV_STATE_THROTTLE_OFF : GOV_STATE_THROTTLE_HOLD, getGovernorState());
        EXPECT_FLOAT_EQ(0, getGovernorOutput());
    }
}

TEST_F(GovernorDirectTest, IdleAndSpoolupBaselineRemainsUnchanged)
{
    ASSERT_NO_FATAL_FAILURE(InitDisarmed());
    input.throttle = 0.30f;
    input.throttleOff = false;
    armingFlags = ARMED;
    Update();
    ASSERT_EQ(GOV_STATE_THROTTLE_IDLE, getGovernorState());
    EXPECT_NEAR(0.25f, getGovernorOutput(), 1e-6f);
    Update();
    ASSERT_EQ(GOV_STATE_SPOOLUP, getGovernorState());
    EXPECT_NEAR(0.30f, getGovernorOutput(), 1e-6f);
    Update();
    ExpectActiveOutput(0.30f, 0);
}

TEST_F(GovernorDirectTest, BypassRemainsCurveDriven)
{
    // Curve units are 1/200: points map to 0.20, 0.25, ... 0.60 over
    // collective -1..+1, so each collective position selects a distinct value.
    uint8_t point = 40;
    for (auto &value : governorConfigMutable()->gov_bypass_throttle) {
        value = point;
        point += 10;
    }
    ASSERT_NO_FATAL_FAILURE(EnterActive(0.50f));
    input.yaw = 0.20f;
    Update();
    ExpectActiveOutput(0.60f, 0.20f);
    input.bypass = true;

    const struct {
        float collective;
        float output;
    } cases[] = {
        {  0.000f, 0.400f }, // centre point
        { -1.000f, 0.200f }, // first point
        {  1.000f, 0.600f }, // last point
        { -0.500f, 0.300f }, // exact point below centre
        {  0.125f, 0.425f }, // interpolated between points
    };

    for (const auto &test : cases) {
        SCOPED_TRACE(test.collective);
        input.collective = test.collective;
        Update();
        ASSERT_EQ(GOV_STATE_BYPASS, getGovernorState());
        // TTA is still calculated, but bypass output follows the curve only.
        EXPECT_NEAR(0.20f, getTTAIncrease(), 1e-6f);
        EXPECT_NEAR(test.output, getGovernorOutput(), 1e-6f);
    }
}

// Separate TTA loop: electric governor with a motorised tail.
// Headspeed 2000 = 20000 motor rpm, tail idle 0.05, 1 kHz loop.
class GovernorTTALoopTest : public GovernorDirectTest {
protected:
    void SetUp() override
    {
        GovernorDirectTest::SetUp();
        governorConfigMutable()->gov_mode = GOV_MODE_ELECTRIC;
        governorConfigMutable()->gov_tracking_time = 50;
        governorConfigMutable()->gov_d_filter = 50;
        mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_MOTORIZED;
        profile.governor.gain = 50;
        profile.governor.p_gain = 30;
        profile.governor.i_gain = 60;
        profile.governor.p_limit = 20;
        profile.governor.i_limit = 95;
        profile.governor.d_limit = 20;
        profile.governor.f_limit = 100;
        profile.governor.collective_curve = 20;
        profile.governor.tta_gain = 50;         // 0.4 throttle per unit of tail demand
        profile.governor.tta_limit = 20;
        input.airborne = true;
        input.tailDemand = 0.25f;
    }

    void HeadSpeed(float ratio) { input.rpm = 20000 * ratio; }

    void Run(int n) { while (n--) Update(); }

    void EnterGoverned()
    {
        ASSERT_NO_FATAL_FAILURE(InitDisarmed());
        input.throttle = 0.50f;
        input.throttleOff = false;
        armingFlags = ARMED;
        for (int i = 0; i < 5000 && getGovernorState() != GOV_STATE_ACTIVE; ++i)
            Update();
        ASSERT_EQ(GOV_STATE_ACTIVE, getGovernorState());
        Run(500);       // the headspeed starts with a step from zero
    }
};

TEST_F(GovernorTTALoopTest, GovernedWhileTheTailIsInControl)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = 0.06f;
    Run(500);
    EXPECT_NEAR(base, getGovernorOutput(), 1e-4f);
    EXPECT_FLOAT_EQ(0, getTTAIncrease());
}

TEST_F(GovernorTTALoopTest, AssistIsThrottleIndependentOfTheGovernorGains)
{
    for (int gain : {25, 50, 100}) {
        SCOPED_TRACE(gain);
        profile.governor.gain = gain;
        input.tailDemand = 0.25f;
        HeadSpeed(1);
        ASSERT_NO_FATAL_FAILURE(EnterGoverned());
        const float base = getGovernorOutput();
        input.tailDemand = -0.20f;              // 0.25 below the idle
        Run(5);
        EXPECT_NEAR(base + 0.4f * 0.25f, getGovernorOutput(), 1e-3f);
        HeadSpeed(1.05f);                       // the governor must not pull it back
        Run(100);
        EXPECT_NEAR(base + 0.4f * 0.25f, getGovernorOutput(), 1e-3f);
    }
}

TEST_F(GovernorTTALoopTest, AssistEndsAtTheHeadSpeedCeiling)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -1.0f;
    HeadSpeed(1.20f);
    Run(1000);
    EXPECT_LE(getGovernorOutput(), base + 2e-3f);
}

TEST_F(GovernorTTALoopTest, GovernorWinsWhenTheHeadSpeedIsLow)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = 0.04f;                   // TTA active, but asks for next to nothing
    HeadSpeed(0.90f);
    Run(200);
    EXPECT_GT(getGovernorOutput(), base + 0.10f);
}

TEST_F(GovernorTTALoopTest, HandbackIsBumpless)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -0.20f;
    HeadSpeed(1.10f);
    Run(200);
    input.tailDemand = 0.25f;
    Update();
    const float first = getGovernorOutput();
    EXPECT_NEAR(base, first, 0.02f);            // the assist is gone, the held throttle stays
    for (int i = 0; i < 100; i++) {
        const float last = getGovernorOutput();
        Update();
        EXPECT_NEAR(last, getGovernorOutput(), 0.005f);
    }
    EXPECT_LT(getGovernorOutput(), first);      // and the governor takes the headspeed back
}

TEST_F(GovernorTTALoopTest, NoAssistWhenSuspended)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.suspend = true;
    input.tailDemand = -1.0f;
    Run(300);
    EXPECT_NEAR(base, getGovernorOutput(), 1e-4f);
}

// A calm hover can read as landed, so TTA must still answer a clear demand
TEST_F(GovernorTTALoopTest, LandedNeedsAClearDemand)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.airborne = false;
    input.tailDemand = 0.0f;                    // 0.05 below the idle
    Run(1000);
    EXPECT_NEAR(base, getGovernorOutput(), 1e-4f);
    input.tailDemand = -0.25f;                  // 0.30 below the idle
    Run(1000);
    EXPECT_NEAR(base + 0.4f * 0.2f, getGovernorOutput(), 1e-3f);
}

// The RPM filter lags, so a rising headspeed has to end the assist before the ceiling
TEST_F(GovernorTTALoopTest, RisingHeadSpeedFadesTheAssistEarly)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -0.95f;                  // asks for 0.4
    for (int i = 0; i < 60; i++) {              // 2.5 per second
        HeadSpeed(1 + 0.0025f * i);
        Update();
    }
    EXPECT_LT(getGovernorOutput(), base + 0.02f);   // 15 % now, 20 % within the lead time
    HeadSpeed(1.05f);
    Run(200);
    EXPECT_NEAR(base + 0.4f, getGovernorOutput(), 2e-3f);
}

TEST_F(GovernorTTALoopTest, ProfileReloadDoesNotKeepTheAssistInTheGovernor)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -0.75f;
    Run(50);
    ASSERT_GT(getGovernorOutput(), base + 0.2f);
    governorInitProfile(&profile);
    input.tailDemand = 0.25f;
    Run(5);
    EXPECT_NEAR(base, getGovernorOutput(), 0.01f);
}

TEST_F(GovernorTTALoopTest, DisablingMidAssistDoesNotKeepItInTheGovernor)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -0.75f;
    Run(50);
    ASSERT_GT(getGovernorOutput(), base + 0.2f);
    profile.governor.tta_gain = 0;
    governorInitProfile(&profile);
    Run(5);
    EXPECT_NEAR(base, getGovernorOutput(), 0.01f);
    EXPECT_FLOAT_EQ(0, getTTAIncrease());
}

TEST_F(GovernorTTALoopTest, ThrottleHoldEndsTTA)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    input.tailDemand = -0.75f;
    HeadSpeed(1.05f);
    Run(200);
    ASSERT_GT(getTTAIncrease(), 0.04f);
    input.throttleOff = true;
    Update();
    ASSERT_NE(GOV_STATE_ACTIVE, getGovernorState());
    EXPECT_FLOAT_EQ(0, getTTAIncrease());
}

TEST_F(GovernorTTALoopTest, PitchTailStaysInTheGovernor)
{
    mixerConfigMutable()->tail_rotor_mode = TAIL_MODE_VARIABLE;
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = -1.0f;
    Run(5);
    EXPECT_NEAR(base, getGovernorOutput(), 1e-4f);
    input.yaw = 0.10f;
    Update();
    EXPECT_NEAR(0.4f * 0.10f / 1.5f, getTTAIncrease(), 1e-6f);
}

// gov_tta_threshold and gov_use_tta_banking. The headspeed target is read from DEBUG(TTA, 4),
// the bank from DEBUG(TTA, 6), which is -bank - 1 during a release.
class GovernorTTABankingTest : public GovernorTTALoopTest {
protected:
    void SetUp() override
    {
        GovernorTTALoopTest::SetUp();
        profile.governor.flags |= BIT(GOV_FLAG_TTA_BANKING);
        profile.governor.tta_bank_limit = 10;
        profile.governor.tta_bank_rate = 20;    // 400 rpm/s
        profile.governor.tta_bank_release = 50;
        debugMode = DEBUG_TTA;
        input.yawSetpoint = 0;
    }

    int Target() { return debug[4]; }
    int Bank() { return debug[6]; }

    // TTA speeds the headspeed up from 2000 to the given ratio
    void Assist(float ratio)
    {
        input.tailDemand = -0.20f;
        Update();
        HeadSpeed(ratio);
        Run(200);
    }
};

TEST_F(GovernorTTABankingTest, ThresholdStartsTTAAboveTheIdle)
{
    profile.governor.tta_threshold = 200;
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = 0.10f;                   // above the idle, below the threshold
    Run(200);
    EXPECT_NEAR(base + 0.4f * 0.10f, getGovernorOutput(), 5e-3f);
}

TEST_F(GovernorTTABankingTest, BanksTheHeadSpeedThatTTAAdded)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    Assist(1.05f);
    EXPECT_NEAR(100, Bank(), 3);
}

TEST_F(GovernorTTABankingTest, DoesNotBankHeadSpeedThatWasThereBefore)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    HeadSpeed(1.08f);                           // e.g. from unloading the rotor
    Run(100);
    input.tailDemand = 0.04f;                   // a tiny TTA
    Run(100);
    EXPECT_LT(Bank(), 5);
}

TEST_F(GovernorTTABankingTest, BankIsLimited)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    Assist(1.18f);
    EXPECT_NEAR(200, Bank(), 3);
}

TEST_F(GovernorTTABankingTest, BankIsHeldAtFullTorqueRateAndWindsDownAtCentre)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    Assist(1.05f);
    input.yawSetpoint = -400 * mixerRotationSign();  // full rate in the torque direction
    input.tailDemand = 0.25f;
    Run(300);
    EXPECT_NEAR(100, Bank(), 3);
    EXPECT_NEAR(2100, Target(), 5);
    input.yawSetpoint = 0;
    Run(300);
    EXPECT_EQ(0, Bank());
    EXPECT_NEAR(2000, Target(), 5);
}

TEST_F(GovernorTTABankingTest, ReleaseCutsThrottleAndDropsTheBank)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    Assist(1.05f);
    input.tailDemand = 0.80f;                   // tail beyond the release point
    Run(100);
    EXPECT_NEAR(base - 0.4f * 0.30f, getGovernorOutput(), 0.02f);
    EXPECT_LT(Bank(), 0);
}

TEST_F(GovernorTTABankingTest, ReleaseStopsAtTheRequestedHeadSpeed)
{
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    const float base = getGovernorOutput();
    input.tailDemand = 0.80f;
    Run(200);
    EXPECT_NEAR(base, getGovernorOutput(), 5e-3f);
}

TEST_F(GovernorTTABankingTest, NoBankOrReleaseWhenOff)
{
    profile.governor.flags &= ~BIT(GOV_FLAG_TTA_BANKING);
    ASSERT_NO_FATAL_FAILURE(EnterGoverned());
    Assist(1.05f);
    input.tailDemand = 0.80f;
    Run(100);
    EXPECT_EQ(0, Bank());
}
