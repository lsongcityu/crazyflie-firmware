// File under test jumping_state.c
#include "jumping_state.h"

#include <math.h>
#include "unity.h"
#include "quatcompress.h"

#define AIR 0.2f      // g, acc.z in the air
#define STANCE 3.0f   // g, acc.z in stance
#define DIP 1.5f      // g, below the default threshold of 2.0 g

static jumpingState_t js;

// An attitude that changes with the time, so a test can tell which sample was kept
// (0.57 deg per tick: neighbouring ticks never compress to the same value)
static quaternion_t attitudeAt(uint32_t tick) {
  const float half = 0.005f * tick;
  const quaternion_t q = {.x = 0.0f, .y = 0.0f, .z = sinf(half), .w = cosf(half)};
  return q;
}

static uint32_t compressedAttitudeAt(uint32_t tick) {
  const quaternion_t q = attitudeAt(tick);
  const float v[4] = {q.x, q.y, q.z, q.w};
  return quatcompress(v);
}

// One sample at time `tick`, with gyro (g, 2g, -g) deg/s
static void feed(float accZ, float g, uint32_t tick) {
  const Axis3f acc = {.x = 0.0f, .y = 0.0f, .z = accZ};
  const Axis3f gyro = {.x = g, .y = 2.0f * g, .z = -g};
  const quaternion_t q = attitudeAt(tick);
  jumpingStateUpdate(&js, &acc, &gyro, &q, tick);
}

// Samples at ticks first..last (inclusive)
static void feedRange(float accZ, float g, uint32_t first, uint32_t last) {
  for (uint32_t tick = first; tick <= last; tick++) {
    feed(accZ, g, tick);
  }
}

void setUp(void) {
  jumpingStateInit(&js);
}

void tearDown(void) {
  // Empty
}


void testThatItStartsInAirWithTheDefaults() {
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT16(0, js.hops);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, js.accZThreshold);
  TEST_ASSERT_EQUAL_UINT16(5, js.debounce);
}


void testThatALandingNeedsTheDebounceSamples() {
  // Test
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 0.0f, 100, 103);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);

  // Test
  feed(STANCE, 0.0f, 104);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(1, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT16(1, js.hops);
}


void testThatALandingIsBackdatedToItsFirstSample() {
  // Test
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 0.0f, 100, 110);

  // Assert
  TEST_ASSERT_EQUAL_UINT32(100, js.edgeTick);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(100), js.edgeQ);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(100), js.landQ);
}


void testThatAShortSpikeIsIgnored() {
  // Test
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 0.0f, 100, 103);
  feedRange(AIR, 0.0f, 104, 199);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT16(0, js.hops);

  // Test: a real landing afterwards keeps its own first sample
  feedRange(STANCE, 0.0f, 200, 204);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(1, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT32(200, js.edgeTick);
}


void testThatATakeoffIsBackdatedAndEndsTheStanceMean() {
  // Fixture: stance from 100 to 119 with gyro x = 1
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 1.0f, 100, 119);

  // Test: takeoff from 120, with a different gyro that must not be in the mean
  feedRange(AIR, 50.0f, 120, 123);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(1, js.jumpingState);

  // Test
  feed(AIR, 50.0f, 124);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT32(120, js.edgeTick);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(120), js.takeoffQ);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(100), js.landQ);
  TEST_ASSERT_EQUAL_UINT16(20, js.stanceSamples);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, js.gyroMean.x);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, js.gyroMean.y);
  TEST_ASSERT_EQUAL_FLOAT(-1.0f, js.gyroMean.z);
}


void testThatADipInStanceIsPartOfTheStance() {
  // Fixture
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 1.0f, 100, 109);

  // Test: 3 samples below the threshold, then stance again
  feedRange(DIP, 4.0f, 110, 112);
  feedRange(STANCE, 1.0f, 113, 119);
  feedRange(AIR, 0.0f, 120, 124);

  // Assert: one hop, takeoff at 120, 20 stance samples with 3 of them at 4 deg/s
  TEST_ASSERT_EQUAL_UINT16(1, js.hops);
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT32(120, js.edgeTick);
  TEST_ASSERT_EQUAL_UINT16(20, js.stanceSamples);
  TEST_ASSERT_EQUAL_FLOAT(29.0f / 20.0f, js.gyroMean.x);
}


void testThatTheGyroOfAnIgnoredSpikeIsDropped() {
  // Fixture: a spike with a large gyro
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 100.0f, 100, 103);
  feedRange(AIR, 0.0f, 104, 199);

  // Test: a hop with gyro x = 1
  feedRange(STANCE, 1.0f, 200, 219);
  feedRange(AIR, 0.0f, 220, 224);

  // Assert
  TEST_ASSERT_EQUAL_UINT16(20, js.stanceSamples);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, js.gyroMean.x);
}


void testThatADebounceOfOneOrZeroSwitchesAtOnce() {
  // Fixture
  js.debounce = 1;
  feedRange(AIR, 0.0f, 0, 99);

  // Test
  feed(STANCE, 0.0f, 100);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(1, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT32(100, js.edgeTick);

  // Test
  js.debounce = 0;
  feed(AIR, 0.0f, 101);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT32(101, js.edgeTick);
  TEST_ASSERT_EQUAL_UINT16(1, js.stanceSamples);
}


void testThatTheThresholdItselfIsAir() {
  // Test
  feedRange(2.0f, 0.0f, 0, 99);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, js.jumpingState);
  TEST_ASSERT_EQUAL_UINT16(0, js.hops);
}


void testThatHopsCountsLandings() {
  // Test: a hop and the landing of the next one
  feedRange(AIR, 0.0f, 0, 99);
  feedRange(STANCE, 0.0f, 100, 339);
  feedRange(AIR, 0.0f, 340, 999);
  feedRange(STANCE, 0.0f, 1000, 1004);

  // Assert: the takeoff attitude of the first hop is kept through the next landing
  TEST_ASSERT_EQUAL_UINT16(2, js.hops);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(1000), js.landQ);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(340), js.takeoffQ);

  // Test: the second takeoff
  feedRange(STANCE, 0.0f, 1005, 1239);
  feedRange(AIR, 0.0f, 1240, 1300);

  // Assert: the landing attitude is kept through the takeoff
  TEST_ASSERT_EQUAL_UINT16(2, js.hops);
  TEST_ASSERT_EQUAL_UINT16(240, js.stanceSamples);
  TEST_ASSERT_EQUAL_UINT32(1240, js.edgeTick);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(1000), js.landQ);
  TEST_ASSERT_EQUAL_UINT32(compressedAttitudeAt(1240), js.takeoffQ);
}
