#include <unity.h>
#include "step_detector.h"
#include "../../src/services/cadence_tracker.cpp"
#include "../../src/services/step_detector.cpp"

uint32_t mockMillisValue = 0;
MockSerial Serial;

static uint32_t swap32(uint32_t v) {
    return ((v >> 24) & 0xFFU) |
           ((v >> 8) & 0xFF00U) |
           ((v << 8) & 0xFF0000U) |
           ((v << 24) & 0xFF000000U);
}

static uint16_t swap16(uint16_t v) {
    return (uint16_t)(((v >> 8) & 0x00FFU) | ((v << 8) & 0xFF00U));
}

static bool simulateStepPulse(StepDetector& detector, uint8_t activityState, uint32_t startMs) {
    // Rising edge above 1.0g + 0.35g threshold
    bool onRise = detector.processSample(0.0f, 0.0f, 1.55f, activityState, startMs);
    if (onRise) return true;
    // Falling edge below 1.0g + 0.175g confirms heel strike
    return detector.processSample(0.0f, 0.0f, 1.05f, activityState, startMs + 40);
}

void setUp(void) {}
void tearDown(void) {}

void test_step_detection_threshold_and_refractory_debounce(void) {
    StepDetector detector;
    detector.begin();

    // Sub-threshold vertical acceleration (Az = 1.20g -> aVert = 0.20g < 0.35g)
    TEST_ASSERT_FALSE(detector.processSample(0.0f, 0.0f, 1.20f, STATE_CODE_WALK, 1000));
    TEST_ASSERT_FALSE(detector.processSample(0.0f, 0.0f, 1.00f, STATE_CODE_WALK, 1050));
    TEST_ASSERT_EQUAL_UINT32(0, detector.getTotalSteps());

    // Valid step 1 at t = 1500..1540
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_WALK, 1500));
    TEST_ASSERT_EQUAL_UINT32(1, detector.getTotalSteps());
    TEST_ASSERT_EQUAL_UINT16(1, detector.getWalkSteps());

    // Pulse inside 260 ms refractory window (1540 + 100 = 1640) must be ignored
    TEST_ASSERT_FALSE(simulateStepPulse(detector, STATE_CODE_WALK, 1640));
    TEST_ASSERT_EQUAL_UINT32(1, detector.getTotalSteps());

    // Pulse after refractory window (1540 + 300 = 1840) must be counted
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_WALK, 1840));
    TEST_ASSERT_EQUAL_UINT32(2, detector.getTotalSteps());
}

void test_activity_gating_and_breakdown_counters(void) {
    StepDetector detector;
    detector.begin();

    // Ineligible activities (idle, sitting, falls) must not increment counts
    TEST_ASSERT_FALSE(simulateStepPulse(detector, STATE_CODE_IDLE, 1000));
    TEST_ASSERT_FALSE(simulateStepPulse(detector, STATE_CODE_SIT_DOWN, 1500));
    TEST_ASSERT_FALSE(simulateStepPulse(detector, STATE_CODE_FALL_FORWARD, 2000));
    TEST_ASSERT_FALSE(simulateStepPulse(detector, STATE_CODE_FALL_GENERIC, 2500));
    TEST_ASSERT_EQUAL_UINT32(0, detector.getTotalSteps());

    // Eligible locomotion activities attribute to their dedicated counters
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_WALK, 3000));
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_RUN, 3500));
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_STAIRS_UP, 4000));
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_STAIRS_DOWN, 4500));
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_JUMP, 5000));

    TEST_ASSERT_EQUAL_UINT32(5, detector.getTotalSteps());
    TEST_ASSERT_EQUAL_UINT16(1, detector.getWalkSteps());
    TEST_ASSERT_EQUAL_UINT16(1, detector.getRunSteps());
    TEST_ASSERT_EQUAL_UINT16(2, detector.getStairsSteps());
    TEST_ASSERT_EQUAL_UINT16(1, detector.getUnclassifiedSteps());
}

void test_ground_contact_time_estimation_and_ema_smoothing(void) {
    StepDetector detector;
    detector.begin();

    // Running step 1: impact at t = 1000, peak pitch rate at t = 1150, toe-off at t = 1220 (GCT = 220 ms)
    detector.processSample(0.0f, 0.0f, 1.80f, 10.0f, STATE_CODE_RUN, 1000);
    detector.processSample(0.0f, 0.0f, 1.05f, 20.0f, STATE_CODE_RUN, 1050);
    detector.processSample(0.0f, 0.0f, 1.15f, 80.0f, STATE_CODE_RUN, 1150);
    detector.processSample(0.0f, 0.0f, 1.10f, 40.0f, STATE_CODE_RUN, 1220);

    TEST_ASSERT_EQUAL_UINT16(220, detector.getAverageGctMs());

    // Running step 2: impact at t = 1600, toe-off at t = 1860 (GCT = 260 ms)
    // EMA: 0.7 * 220 + 0.3 * 260 = 154 + 78 = 232 ms
    detector.processSample(0.0f, 0.0f, 1.85f, 12.0f, STATE_CODE_RUN, 1600);
    detector.processSample(0.0f, 0.0f, 1.05f, 20.0f, STATE_CODE_RUN, 1650);
    detector.processSample(0.0f, 0.0f, 1.15f, 90.0f, STATE_CODE_RUN, 1780);
    detector.processSample(0.0f, 0.0f, 1.10f, 50.0f, STATE_CODE_RUN, 1860);

    TEST_ASSERT_EQUAL_UINT16(232, detector.getAverageGctMs());
}

void test_restore_state_and_big_endian_payload_encoding(void) {
    StepDetector detector;
    detector.begin();
    detector.restoreState(1024, 600, 300, 100, 24);

    // Add two walking steps 500 ms apart -> 120 SPM, total 1026, walk 602
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_WALK, 1000));
    TEST_ASSERT_TRUE(simulateStepPulse(detector, STATE_CODE_WALK, 1500));

    StepCounterPayload payload = detector.getPayload(1600);
    TEST_ASSERT_EQUAL_UINT32(1026, swap32(payload.total_steps));
    TEST_ASSERT_EQUAL_UINT16(602, swap16(payload.walk_steps));
    TEST_ASSERT_EQUAL_UINT16(300, swap16(payload.run_steps));
    TEST_ASSERT_EQUAL_UINT16(100, swap16(payload.stairs_steps));
    TEST_ASSERT_EQUAL_UINT16(24, swap16(payload.unclassified_steps));
    TEST_ASSERT_EQUAL_UINT8(120, payload.cadence_spm);

    detector.reset();
    TEST_ASSERT_EQUAL_UINT32(0, detector.getTotalSteps());
    TEST_ASSERT_EQUAL_UINT8(0, detector.calculateCadence(1700));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_step_detection_threshold_and_refractory_debounce);
    RUN_TEST(test_activity_gating_and_breakdown_counters);
    RUN_TEST(test_ground_contact_time_estimation_and_ema_smoothing);
    RUN_TEST(test_restore_state_and_big_endian_payload_encoding);
    return UNITY_END();
}
