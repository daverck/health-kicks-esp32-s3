#include <unity.h>
#include "cadence_tracker.h"
#include "../../src/services/cadence_tracker.cpp"

uint32_t mockMillisValue = 0;
MockSerial Serial;

void setUp(void) {}
void tearDown(void) {}

void test_compute_steps_per_minute_edge_cases_and_clamping(void) {
    TEST_ASSERT_EQUAL_UINT8(0, CadenceTracker::computeStepsPerMinute(0, 1000));
    TEST_ASSERT_EQUAL_UINT8(0, CadenceTracker::computeStepsPerMinute(1, 199));
    TEST_ASSERT_EQUAL_UINT8(120, CadenceTracker::computeStepsPerMinute(2, 1000));
    TEST_ASSERT_EQUAL_UINT8(180, CadenceTracker::computeStepsPerMinute(3, 1000));
    // Extreme rate clamps to uint8 max (255 SPM)
    TEST_ASSERT_EQUAL_UINT8(255, CadenceTracker::computeStepsPerMinute(10, 500));
}

void test_calculate_cadence_returns_zero_when_idle_or_single_step(void) {
    CadenceTracker tracker(5000, 3000);

    // No steps recorded yet
    TEST_ASSERT_EQUAL_UINT8(0, tracker.calculateCadence(1000, 0));

    // Only one step cannot define an interval
    tracker.addStepTimestamp(1000);
    TEST_ASSERT_EQUAL_UINT8(0, tracker.calculateCadence(1500, 1000));

    // Two steps at 120 SPM, then timeout (> 3000 ms since last step)
    tracker.addStepTimestamp(1500);
    TEST_ASSERT_EQUAL_UINT8(120, tracker.calculateCadence(2000, 1500));
    TEST_ASSERT_EQUAL_UINT8(0, tracker.calculateCadence(4501, 1500));
}

void test_sliding_window_drops_stale_timestamps(void) {
    CadenceTracker tracker(5000, 3000);

    // Slow initial steps at t = 1000, 2000 (60 SPM)
    tracker.addStepTimestamp(1000);
    tracker.addStepTimestamp(2000);
    TEST_ASSERT_EQUAL_UINT8(60, tracker.calculateCadence(2500, 2000));

    // Fast running steps at t = 7000, 7333, 7666 (~180 SPM)
    // Timestamps 1000 and 2000 are older than 5000 ms at now = 7700 and must be evicted
    tracker.addStepTimestamp(7000);
    tracker.addStepTimestamp(7333);
    tracker.addStepTimestamp(7666);

    uint8_t cadence = tracker.calculateCadence(7700, 7666);
    TEST_ASSERT_EQUAL_UINT32(3, tracker.getTimestampCount());
    TEST_ASSERT_UINT8_WITHIN(1, 180, cadence);
}

void test_ring_buffer_wraparound_and_reset(void) {
    CadenceTracker tracker(20000, 3000);

    // Insert more than MAX_CADENCE_HISTORY (32) steps spaced by 500 ms (120 SPM)
    uint32_t t = 1000;
    for (size_t i = 0; i < CadenceTracker::MAX_CADENCE_HISTORY + 10; ++i) {
        tracker.addStepTimestamp(t);
        t += 500;
    }

    uint32_t lastStep = t - 500;
    TEST_ASSERT_EQUAL_UINT32(CadenceTracker::MAX_CADENCE_HISTORY, tracker.getTimestampCount());
    TEST_ASSERT_EQUAL_UINT8(120, tracker.calculateCadence(lastStep + 100, lastStep));

    tracker.reset();
    TEST_ASSERT_EQUAL_UINT32(0, tracker.getTimestampCount());
    TEST_ASSERT_EQUAL_UINT8(0, tracker.calculateCadence(lastStep + 100, lastStep));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_compute_steps_per_minute_edge_cases_and_clamping);
    RUN_TEST(test_calculate_cadence_returns_zero_when_idle_or_single_step);
    RUN_TEST(test_sliding_window_drops_stale_timestamps);
    RUN_TEST(test_ring_buffer_wraparound_and_reset);
    return UNITY_END();
}
