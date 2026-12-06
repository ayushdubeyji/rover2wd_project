#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "animal_behavior.h"
#include "auto_escape.h"
#include "bio_nav.h"
#include "imu_yaw_math.h"
#include "local_map_2d.h"
#include "motor_ramp_math.h"
#include "network_failover.h"
#include "odometry_fusion.h"
#include "protocol.h"
#include "rover_arbitration.h"
#include "tof_projection.h"
#include "ultrasonic_filter.h"

namespace {

static constexpr float PI_F = 3.14159265359f;

void fillSimulatedScanFrame(const float rover_x,
                            const float rover_y,
                            const float rover_yaw,
                            float (*wallDistFn)(float wx, float wy, float dx, float dy),
                            uint16_t out_tof_mm[64],
                            uint16_t& out_rear_mm) {
  const float cy = cosf(rover_yaw);
  const float sy = sinf(rover_yaw);
  for (int i = 0; i < 64; ++i) out_tof_mm[i] = ROVER2WD_TOF_INVALID_MM;

  for (int c = 0; c < 8; ++c) {
    float ux = 1.0f, uy = 0.0f, uz = 0.0f;
    TofProjection::unitRay(8, 3, c, ux, uy, uz);
    const float dx = ux * cy - uy * sy;
    const float dy = ux * sy + uy * cy;
    const float norm = hypotf(dx, dy);
    const float d_wall_m = wallDistFn(rover_x + 0.050f * cy, rover_y + 0.050f * sy, dx / norm, dy / norm);
    const uint16_t d_mm = (d_wall_m >= 3.9f)
                              ? ROVER2WD_TOF_INVALID_MM
                              : static_cast<uint16_t>(lroundf((d_wall_m / norm) * 1000.0f));
    for (int r = 2; r <= 5; ++r) {
      out_tof_mm[r * 8 + c] = d_mm;
    }
  }
  const float rear_m = wallDistFn(rover_x - 0.075f * cy, rover_y - 0.075f * sy, -cy, -sy);
  out_rear_mm = (rear_m >= 2.0f) ? ROVER2WD_TOF_INVALID_MM : static_cast<uint16_t>(lroundf(rear_m * 1000.0f));
}

// Boxed-in room around (0,0) EXCEPT a clear corridor heading East/South (-90 deg = -PI/2, i.e. y < 0):
// North wall at x = +0.45m, South wall at x = -0.45m, West wall at y = +0.45m;
// East side (y < 0) is open out to 2.25m!
float boxWithSouthEastCorridor(float ox, float oy, float dx, float dy) {
  float best = 4.0f;
  if (dx > 1e-4f) {
    float t = (0.45f - ox) / dx;
    if (t > 0.0f && t < best) best = t;
  }
  if (dx < -1e-4f) {
    float t = (-0.45f - ox) / dx;
    if (t > 0.0f && t < best) best = t;
  }
  if (dy > 1e-4f) {
    float t = (0.45f - oy) / dy;
    if (t > 0.0f && t < best) best = t;
  }
  if (dy < -1e-4f) {
    float t = (-2.25f - oy) / dy;
    if (t > 0.0f && t < best) best = t;
  }
  return best;
}

void testTofGroundProjectionAllPitches() {
  const float pitches[] = {-15.0f, -8.0f, 0.0f, 12.0f, 25.0f};
  for (float pitch_deg : pitches) {
    uint16_t cells[64];
    for (int i = 0; i < 64; ++i) cells[i] = ROVER2WD_TOF_INVALID_MM;

    const float pitch_rad = pitch_deg * TofProjection::DEG2RAD_F;
    const float cp = cosf(pitch_rad), sp = sinf(pitch_rad);

    // Place synthetic floor returns wherever a unit ray hits z = 0
    for (int r = 0; r < 8; ++r) {
      for (int c = 0; c < 8; ++c) {
        float ux = 1.0f, uy = 0.0f, uz = 0.0f;
        TofProjection::unitRay(8, r, c, ux, uy, uz);
        const float rz = -ux * sp + uz * cp;
        if (rz < -0.08f) {
          const float d_floor_mm = (RoverConfig::TOF_MOUNT_Z_MM - 5.0f) / (-rz);
          if (d_floor_mm > 50.0f && d_floor_mm < 3500.0f) {
            cells[r * 8 + c] = static_cast<uint16_t>(lroundf(d_floor_mm));
          }
        }
      }
    }

    uint16_t col_min[8];
    uint16_t mf = 0, lc = 0, rc = 0;
    TofProjection::computeClearances(cells, true, false, pitch_deg, col_min, mf, lc, rc);
    assert(mf == ROVER2WD_TOF_INVALID_MM);
    assert(lc == ROVER2WD_TOF_INVALID_MM);
    assert(rc == ROVER2WD_TOF_INVALID_MM);

    // Now put a real 200mm-high vertical box at 450mm across upper/mid rows in col 3
    for (int r = 0; r <= 3; ++r) {
      cells[r * 8 + 3] = 450u;
    }
    TofProjection::computeClearances(cells, true, false, pitch_deg, col_min, mf, lc, rc);
    assert(mf < 600u);
  }
  printf("PASS testTofGroundProjectionAllPitches\n");
}

void test2DMapMemoryAnd360HeadingSelection() {
  LocalMap2D map;
  uint16_t tof[64];
  uint16_t rear_mm = ROVER2WD_TOF_INVALID_MM;

  // Sweep 360 degrees in 15-degree steps and populate persistent 2D map memory
  for (int k = 0; k < 24; ++k) {
    const float yaw = static_cast<float>(k) * (2.0f * PI_F / 24.0f);
    fillSimulatedScanFrame(0.0f, 0.0f, yaw, boxWithSouthEastCorridor, tof, rear_mm);
    map.updateFromSensors(0.0f, 0.0f, yaw, tof, true, ROVER2WD_TOF_CELLS_8X8, 0.0f, rear_mm, true);
  }

  // Verify walls on +X, -X, +Y are occupied, and corridor along -Y (yaw = -PI/2) is free
  assert(map.getCellWorld(0.45f, 0.0f) >= LocalMap2D::OCC_THRESH);
  assert(map.getCellWorld(-0.45f, 0.0f) >= LocalMap2D::OCC_THRESH);
  assert(map.getCellWorld(0.0f, 0.45f) >= LocalMap2D::OCC_THRESH);
  assert(map.getCellWorld(0.0f, -0.95f) <= LocalMap2D::FREE_THRESH);

  const CorridorScoreResult best = map.scoreBestCorridor(0.0f, 0.0f, 0.0f, 0.30f);
  assert(best.found_clear);
  assert(best.best_clear_m >= 1.50f);
  assert(fabsf(AutoEscape::wrapPi(best.best_yaw_rad - (-PI_F * 0.5f))) < 0.20f);

  // Test persistent rolling recenter preserves remembered world wall
  map.recenterAround(1.60f, 0.0f);
  assert(map.getCellWorld(0.45f, 0.0f) >= LocalMap2D::OCC_THRESH);
  printf("PASS test2DMapMemoryAnd360HeadingSelection\n");
}

void testRearVl53l0xReverseGuardAndStuckEscape() {
  LocalMap2D map;
  AutoEscape::State esc;
  esc.reset();

  int16_t out_l = 0, out_r = 0;
  bool out_brake = false;

  // 1) Front blocked + Rear clear -> enters REVERSE with negative commands
  AutoEscape::Input in{};
  in.now_ms = 1000;
  in.dt_sec = 0.01f;
  in.imu_ok = true;
  in.enc_alive = true;
  in.odom_yaw_rad = 0.0f;
  in.min_front_mm = 170u;
  in.left_clear_mm = 700u;
  in.right_clear_mm = 300u;
  in.stop_mm = 250u;
  in.max_cap = 850.0f;
  in.rear_ok = true;
  in.rear_mm = 750u;
  in.rear_blocked = false;
  in.map = &map;

  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::REVERSE);
  assert(out_l < 0 && out_r < 0);

  // 2) While reversing, rear obstacle appears (< 180mm) -> immediately brakes & aborts to PIVOT
  in.now_ms = 1100;
  in.rear_mm = 130u;
  in.rear_blocked = true;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::PIVOT);
  assert(out_brake);

  // 3) Curved driving stall detection triggers escape
  esc.reset();
  in.now_ms = 2000;
  in.min_front_mm = 800u;
  in.rear_mm = 800u;
  in.rear_blocked = false;
  in.applied_left_permille = 160;
  in.applied_right_permille = 580;
  in.linear_vel_mps = 0.005f;
  in.angular_vel_radps = 0.01f;
  assert(!esc.step(in, out_l, out_r, out_brake));
  in.now_ms = 2700;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::REVERSE);

  // 4) Reverse stall aborts REVERSE into PIVOT
  in.now_ms = 2720;
  in.applied_left_permille = -400;
  in.applied_right_permille = -400;
  assert(esc.step(in, out_l, out_r, out_brake));
  in.now_ms = 3060;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::PIVOT);

  // 5) Boxed-in scenario triggers 360 scan, populates 2D map, picks -PI/2 corridor, turns & exits
  esc.reset();
  uint16_t tof[64];
  uint16_t rear_mm = 4000u;
  in.now_ms = 5000;
  in.odom_x_m = 0.0f;
  in.odom_y_m = 0.0f;
  in.odom_yaw_rad = 0.0f;
  in.min_front_mm = 180u;
  in.left_clear_mm = 250u;
  in.right_clear_mm = 250u;
  in.rear_mm = 140u;
  in.rear_blocked = true;
  in.applied_left_permille = 0;
  in.applied_right_permille = 0;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::SCAN_360);

  for (int step = 1; step <= 40; ++step) {
    in.now_ms = 5000u + static_cast<uint32_t>(step * 100);
    in.dt_sec = 0.10f;
    in.odom_yaw_rad = AutoEscape::wrapPi(static_cast<float>(step) * (2.0f * PI_F / 36.0f));
    fillSimulatedScanFrame(0.0f, 0.0f, in.odom_yaw_rad, boxWithSouthEastCorridor, tof, rear_mm);
    map.updateFromSensors(0.0f, 0.0f, in.odom_yaw_rad, tof, true, ROVER2WD_TOF_CELLS_8X8, 0.0f, rear_mm, true);
    in.rear_mm = rear_mm;
    in.rear_blocked = (rear_mm < 180u);
    in.min_front_mm = (fabsf(AutoEscape::wrapPi(in.odom_yaw_rad - (-PI_F * 0.5f))) < 0.35f) ? 1800u : 220u;
    esc.step(in, out_l, out_r, out_brake);
    if (esc.phase == AutoEscape::Phase::TURN_TO_BEST) {
      break;
    }
  }
  assert(esc.phase == AutoEscape::Phase::TURN_TO_BEST);
  assert(fabsf(AutoEscape::wrapPi(esc.target_yaw_rad - (-PI_F * 0.5f))) < 0.22f);

  // Align yaw to target_yaw_rad -> exits cleanly
  in.now_ms += 200u;
  in.odom_yaw_rad = esc.target_yaw_rad;
  in.min_front_mm = 1800u;
  assert(!esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::NONE);

  printf("PASS testRearVl53l0xReverseGuardAndStuckEscape\n");
}

void testYawContinuityAndMagCalibration() {
  ImuYawMath::DualYawTracker tracker;
  tracker.reset();

  float q6w = cosf(0.6f), q6x = 0.0f, q6y = 0.0f, q6z = sinf(0.6f);
  float q9w = cosf(1.4f), q9x = 0.0f, q9y = 0.0f, q9z = sinf(1.4f);  // 2.8 rad mag yaw!
  float out_qw = 1.0f, out_qx = 0.0f, out_qy = 0.0f, out_qz = 0.0f;

  // Run in 6-DOF with gz = 0, initial yaw = 1.2 rad
  tracker.yaw_6dof_rad = 1.2f;
  tracker.yaw_out_rad = 1.2f;
  tracker.step(false, true, 0.0f, 0.01f, q6w, q6x, q6y, q6z, q9w, q9x, q9y, q9z,
               out_qw, out_qx, out_qy, out_qz);
  const float yaw_before = tracker.yaw_out_rad;
  assert(fabsf(yaw_before - 1.2f) < 1e-4f);

  // Toggle use_magnetometer ON -> must NOT jump toward 2.8 rad!
  tracker.step(true, true, 0.0f, 0.01f, q6w, q6x, q6y, q6z, q9w, q9x, q9y, q9z,
               out_qw, out_qx, out_qy, out_qz);
  assert(fabsf(ImuYawMath::wrapPi(tracker.yaw_out_rad - yaw_before)) < 1e-4f);
  assert(fabsf(ImuYawMath::wrapPi(ImuYawMath::quatYaw(out_qw, out_qx, out_qy, out_qz) - yaw_before)) < 1e-4f);

  // Rotate 9-DOF by +0.3 rad and toggle OFF -> must NOT jump!
  q9w = cosf(1.55f);
  q9z = sinf(1.55f);
  tracker.step(true, true, 0.0f, 0.01f, q6w, q6x, q6y, q6z, q9w, q9x, q9y, q9z,
               out_qw, out_qx, out_qy, out_qz);
  const float yaw_9dof = tracker.yaw_out_rad;
  assert(fabsf(ImuYawMath::wrapPi(yaw_9dof - 1.5f)) < 1e-3f);

  tracker.step(false, true, 0.0f, 0.01f, q6w, q6x, q6y, q6z, q9w, q9x, q9y, q9z,
               out_qw, out_qx, out_qy, out_qz);
  assert(fabsf(ImuYawMath::wrapPi(tracker.yaw_out_rad - yaw_9dof)) < 1e-4f);
  assert(fabsf(ImuYawMath::wrapPi(ImuYawMath::quatYaw(out_qw, out_qx, out_qy, out_qz) - yaw_9dof)) < 1e-4f);

  // Zero yaw resets both yaw_out_rad and quaternion yaw
  tracker.zeroYaw(q6w, q6x, q6y, q6z, true, ImuYawMath::quatYaw(q9w, q9x, q9y, q9z));
  assert(fabsf(tracker.yaw_out_rad) < 1e-5f);
  assert(fabsf(ImuYawMath::quatYaw(q6w, q6x, q6y, q6z)) < 1e-4f);

  // Magnetometer hard-iron calibrator + EMI spike gating
  ImuYawMath::MagCalibrator cal;
  cal.reset(false);
  const float bx = 2500.0f, by = -1800.0f, bz = 400.0f, rad = 900.0f;
  for (int i = 0; i < 36; ++i) {
    float a = static_cast<float>(i) * (2.0f * PI_F / 36.0f);
    float mx = bx + rad * cosf(a);
    float my = by + rad * sinf(a);
    float mz = bz;
    cal.updateAndFilter(mx, my, mz, 220.0f);
  }
  assert(cal.calibrated);
  float test_mx = bx + rad, test_my = by, test_mz = bz;
  assert(cal.updateAndFilter(test_mx, test_my, test_mz, 220.0f));
  assert(fabsf(test_mx - rad) < 5.0f && fabsf(test_my) < 5.0f);
  float spike_mx = bx + rad * 4.0f, spike_my = by, spike_mz = bz;
  assert(!cal.updateAndFilter(spike_mx, spike_my, spike_mz, 220.0f));

  printf("PASS testYawContinuityAndMagCalibration\n");
}

void testPcS3SourceArbitration() {
  RoverArbitration::ArbiterState arb;
  const uint8_t mac[6] = {0x44, 0x1B, 0xF6, 0x85, 0xE0, 0x18};
  arb.init(false, mac);
  assert(arb.tuning.max_pwm_pct == 85u);
  assert(!arb.tuning.use_magnetometer);
  assert((arb.tuning.flags & TUNE_FLAG_INVERT_LEFT) != 0);

  // PC puts rover in ROS2_NAV and sends velocity
  PcToRoverCmd pc{};
  pc.sof0 = ROVER2WD_SOF0;
  pc.sof1 = ROVER2WD_SOF1;
  pc.pkt_type = PKT_PC_TO_ROVER_CMD;
  pc.version = ROVER2WD_PROTO_VERSION;
  pc.mode = MODE_ROS2_NAV;
  pc.linear_vel_mps = 0.40f;
  arb.applyPcCmd(pc, 100);
  assert(arb.cmd.requested_mode == MODE_ROS2_NAV);
  assert(fabsf(arb.cmd.linear_vel_mps - 0.40f) < 1e-4f);

  // Idle S3 packet (MANUAL, 0 stick) must NOT revert PC mode or PC nav velocity!
  S3ToRoverCmd s3{};
  s3.magic = ROVER2WD_ESPNOW_MAGIC;
  s3.pkt_type = PKT_ESPNOW_S3_CMD;
  s3.mode = MODE_MANUAL;
  s3.flags = S3_FLAG_INVERT_LEFT;
  s3.max_pwm_pct = 85;
  arb.applyS3Cmd(s3, mac, 120);
  assert(arb.cmd.requested_mode == MODE_ROS2_NAV);
  assert(fabsf(arb.cmd.linear_vel_mps - 0.40f) < 1e-4f);

  // S3 pushes non-zero stick -> immediately overrides PC nav velocity
  s3.throttle_permille = 650;
  arb.applyS3Cmd(s3, mac, 140);
  assert(arb.cmd.throttle_permille == 650);
  assert(fabsf(arb.cmd.linear_vel_mps) < 1e-5f);

  // Idle PC packet during active S3 stick must NOT clobber S3 stick or mode
  pc.linear_vel_mps = 0.50f;
  arb.applyPcCmd(pc, 160);
  assert(arb.cmd.throttle_permille == 650);

  // S3 changes mode to S-CURVE and max_pwm_pct to 95 -> idle PC packets must NOT revert!
  s3.throttle_permille = 0;
  s3.mode = MODE_HIGH_SPEED_SCURVE;
  s3.max_pwm_pct = 95;
  arb.applyS3Cmd(s3, mac, 200);
  assert(arb.cmd.requested_mode == MODE_HIGH_SPEED_SCURVE);
  assert(arb.tuning.max_pwm_pct == 95);

  pc.linear_vel_mps = 0.0f;
  arb.applyPcCmd(pc, 220);
  assert(arb.cmd.requested_mode == MODE_HIGH_SPEED_SCURVE);
  assert(arb.tuning.max_pwm_pct == 95);

  printf("PASS testPcS3SourceArbitration\n");
}

void testFrontCasterStuckDetector() {
  AutoEscape::CasterStuckMonitor mon;
  mon.reset();
  uint16_t cols[8] = {1200u, 1180u, 1150u, 1100u, 1120u, 1160u, 1210u, 1250u};

  // Jitter |gz|=0.35 spikes (net yaw < 0.16), spinning-tire wheel slip >= 0.08m with zero IMU accel,
  // stationary median ToF (< 35mm) and Front/Rear US (< 25mm) -> triggers & rolls back odometry!
  bool triggered = false;
  bool rollback = false;
  float ckpt_x = 0.0f;
  float ckpt_y = 0.0f;
  float fake_x = 1.25f;
  float fake_y = 0.40f;
  float jitter_yaw = 0.10f;
  for (uint32_t t = 100u; t <= 900u; t += 20u) {
    const float sign = ((t / 20u) % 2u == 0u) ? 1.0f : -1.0f;
    const float ax = sign * 0.10f;
    const float ay = -sign * 0.10f;
    const float gz = sign * 0.35f;
    jitter_yaw = 0.10f + sign * 0.05f;  // net change <= 0.10 rad (< 0.16) despite |gz|=0.35
    if (t > 100u) {
      fake_x += 0.004f;  // accumulates ~0.12m+ fake wheel slip over 600ms
    }
    cols[3] = static_cast<uint16_t>(1100 + static_cast<int>(sign) * 8);
    if (mon.update(t, 0.02f, true, ax, ay, gz,
                   1.0f, 0.0f, 0.0f, 0.0f,
                   fake_x, fake_y, jitter_yaw,
                   520, 520, true, true, 0.20f, 0.004f, 0.0f,
                   true, cols, true, 900u, true, 950u,
                   rollback, ckpt_x, ckpt_y)) {
      triggered = true;
      break;
    }
  }
  assert(triggered);
  assert(rollback);
  assert(fabsf(ckpt_x - 1.25f) < 1e-4f);
  assert(fabsf(ckpt_y - 0.40f) < 1e-4f);

  // Trigger AutoEscape with caster_stuck -> marks virtual hazard 0.16m ahead, enters 120ms COAST -> 450ms REVERSE
  LocalMap2D map;
  AutoEscape::State esc;
  esc.reset();
  int16_t out_l = 0, out_r = 0;
  bool out_brake = false;

  AutoEscape::Input in{};
  in.now_ms = 1000u;
  in.dt_sec = 0.02f;
  in.imu_ok = true;
  in.enc_alive = true;
  in.odom_x_m = 0.0f;
  in.odom_y_m = 0.0f;
  in.odom_yaw_rad = 0.0f;
  in.min_front_mm = 1100u;
  in.left_clear_mm = 900u;
  in.right_clear_mm = 900u;
  in.stop_mm = 250u;
  in.max_cap = 680.0f;
  in.rear_ok = true;
  in.rear_mm = 900u;
  in.rear_blocked = false;
  in.caster_stuck = true;
  in.map = &map;

  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::COAST);
  assert(esc.isCoasting());
  assert(out_l == 0 && out_r == 0 && !out_brake);
  assert(map.getCellWorld(0.16f, 0.0f) >= LocalMap2D::OCC_THRESH);

  in.caster_stuck = false;
  in.now_ms = 1120u;  // 120ms Hi-Z coast elapsed -> enters Rear-US-guarded REVERSE
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::REVERSE);
  assert(out_l < 0 && out_r < 0);

  // Stays in REVERSE at 1400ms (+280ms) until ~450ms un-wedge finishes
  in.now_ms = 1400u;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::REVERSE);
  in.now_ms = 1580u;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::PIVOT);

  // Second caster-stuck within 7.5s triggers COAST -> 450ms REVERSE -> escalates straight to SCAN_360!
  esc.phase = AutoEscape::Phase::NONE;
  in.now_ms = 2000u;
  in.caster_stuck = true;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::COAST);
  in.caster_stuck = false;
  in.now_ms = 2120u;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::REVERSE);
  in.now_ms = 2580u;
  assert(esc.step(in, out_l, out_r, out_brake));
  assert(esc.phase == AutoEscape::Phase::SCAN_360);

  printf("PASS testFrontCasterStuckDetector\n");
}

void testBrownoutRampAndStagger() {
  MotorRampMath::DualRampState ramp;
  ramp.reset();
  bool hw_brake = false;

  // 1) Dual-wheel launch from 0 -> right wheel staggered by 45ms, left ramps softly over 380ms
  ramp.step(680.0f, 680.0f, 850.0f, 0.01f, 100u, false, hw_brake);
  assert(!hw_brake);
  assert(ramp.left > 0.0f && ramp.left < 35.0f);
  assert(fabsf(ramp.right) < 1e-5f);

  ramp.step(680.0f, 680.0f, 850.0f, 0.01f, 130u, false, hw_brake);
  assert(fabsf(ramp.right) < 1e-5f);

  // After 45ms stagger elapses, right wheel ramps up cleanly too
  ramp.step(680.0f, 680.0f, 850.0f, 0.01f, 150u, false, hw_brake);
  assert(ramp.right > 0.0f && ramp.left > ramp.right);

  // 2) Ramp up past 150 permille, then command zero -> smooth decel ramp (does NOT snap immediately to 0)
  for (uint32_t t = 160u; t <= 300u; t += 10u) {
    ramp.step(680.0f, 680.0f, 850.0f, 0.01f, t, false, hw_brake);
  }
  const float prev_l = ramp.left;
  assert(prev_l > 300.0f && ramp.right > 200.0f);
  ramp.step(0.0f, 0.0f, 850.0f, 0.01f, 310u, false, hw_brake);
  assert(ramp.left > 100.0f && ramp.left < prev_l);

  // 3) Reversal from speed triggers 160ms Hi-Z coast (0,0,no hw_brake)
  ramp.step(-400.0f, -400.0f, 850.0f, 0.01f, 320u, false, hw_brake);
  assert(!hw_brake);
  assert(fabsf(ramp.left) < 1e-5f && fabsf(ramp.right) < 1e-5f);

  ramp.step(-400.0f, -400.0f, 850.0f, 0.01f, 470u, false, hw_brake);
  assert(fabsf(ramp.left) < 1e-5f && fabsf(ramp.right) < 1e-5f);

  ramp.step(-400.0f, -400.0f, 850.0f, 0.01f, 485u, false, hw_brake);
  assert(ramp.left < 0.0f);

  // 4) Active brake request from speed -> coast Hi-Z for 160ms first (hw_brake=false), then hold
  for (uint32_t t = 495u; t <= 620u; t += 10u) {
    ramp.step(-400.0f, -400.0f, 850.0f, 0.01f, t, false, hw_brake);
  }
  assert(ramp.left < -150.0f);
  ramp.step(0.0f, 0.0f, 850.0f, 0.01f, 630u, true, hw_brake);
  assert(!hw_brake);
  assert(fabsf(ramp.left) < 1e-5f);
  ramp.step(0.0f, 0.0f, 850.0f, 0.01f, 800u, true, hw_brake);
  assert(hw_brake);

  // 5) Brownout throttling scales max cap down and softens ramp
  float bo_cap = 850.0f;
  float bo_ramp_ms = static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS);
  MotorRampMath::applyBrownoutThrottle(bo_cap, bo_ramp_ms, 2u);
  assert(bo_cap < 850.0f && bo_cap >= 400.0f);
  assert(bo_ramp_ms > static_cast<float>(RoverConfig::DRV_SOFT_START_RAMP_MS));

  printf("PASS testBrownoutRampAndStagger\n");
}

void testDualAlternatingUltrasonics() {
  UltrasonicFilter::PingScheduler sched;
  sched.reset();
  uint8_t ch = 99u;
  assert(sched.pollNextChannel(100u, ch) && ch == 0u);  // Front 0 deg
  assert(!sched.pollNextChannel(130u, ch));             // < 50ms -> wait
  assert(sched.pollNextChannel(150u, ch) && ch == 1u);  // Rear 180 deg at +50ms
  assert(sched.pollNextChannel(200u, ch) && ch == 0u);  // Front 0 deg at +50ms

  UltrasonicFilter::ChannelFilter front_us;
  front_us.reset();
  // Reject spike < 120us and out-of-range > 23500us
  assert(!UltrasonicFilter::ChannelFilter::isValidPulse(500u, 80u));
  assert(!UltrasonicFilter::ChannelFilter::isValidPulse(500u, 25000u));
  front_us.onEcho(80u, 100u);
  assert(!front_us.detected);

  // Require 3 valid samples before detected=true (~1000us -> ~171mm)
  front_us.onEcho(1000u, 150u);
  assert(!front_us.detected);
  front_us.onEcho(1000u, 250u);
  assert(!front_us.detected);
  front_us.onEcho(1000u, 350u);
  assert(front_us.detected);
  assert(front_us.dist_mm >= 165u && front_us.dist_mm <= 178u);

  // Timeout (>450ms) resets distance to invalid and drops detected after 6 misses
  front_us.checkTimeout(810u);
  assert(front_us.dist_mm == ROVER2WD_TOF_INVALID_MM);
  for (int i = 0; i < 6; ++i) {
    front_us.checkTimeout(810u + static_cast<uint32_t>(i * 50));
  }
  assert(!front_us.detected);

  // Integrate Front (0 deg) and Rear (180 deg) US into LocalMap2D
  LocalMap2D map;
  uint16_t dummy_tof[64];
  for (int i = 0; i < 64; ++i) dummy_tof[i] = ROVER2WD_TOF_INVALID_MM;
  for (int k = 0; k < 4; ++k) {
    map.updateFromSensors(0.0f, 0.0f, 0.0f, dummy_tof, false, ROVER2WD_TOF_CELLS_8X8, 0.0f,
                          320u, true, 180u, true);
  }
  assert(map.getCellWorld(0.255f, 0.0f) >= LocalMap2D::OCC_THRESH);
  assert(map.getCellWorld(-0.395f, 0.0f) >= LocalMap2D::OCC_THRESH);

  printf("PASS testDualAlternatingUltrasonics\n");
}

void testUltrasonicFloorClutterRejection() {
  // Steady ~190mm floor echoes (~1108 us) with open ToF corridor (1400mm) -> NEVER false-block front or rear
  UltrasonicFilter::ChannelFilter us_f;
  UltrasonicFilter::ChannelFilter us_r;
  us_f.reset();
  us_r.reset();

  for (uint32_t k = 0; k < 6u; ++k) {
    const uint32_t t = 100u + k * 100u;
    us_f.onEcho(1108u, t);
    us_r.onEcho(1120u, t + 50u);
    us_f.updateFloorBaseline(true, 0.0f, true);
    us_r.updateFloorBaseline(true, 0.0f, true);
  }
  assert(us_f.detected && us_f.floor_locked);
  assert(us_f.isFloorClutter(0.0f));
  assert(us_r.isFloorClutter(0.0f));
  assert(!UltrasonicFilter::evaluateFrontBlock(us_f, true, 1400u, RoverConfig::FRONT_US_STOP_MM, 0.0f, 400));
  assert(!UltrasonicFilter::evaluateRearBlock(us_r, true, RoverConfig::REAR_GUARD_STOP_MM, 0.0f, -400));

  // Single-sample outlier glitch (90mm = 525us) inside clean 1200mm (7000us) stream -> rejected by MAD gate
  UltrasonicFilter::ChannelFilter mad_f;
  mad_f.reset();
  for (uint32_t k = 0; k < 5u; ++k) {
    mad_f.onEcho(7000u, 100u + k * 100u);
  }
  mad_f.onEcho(525u, 600u);
  assert(mad_f.dist_mm >= 1150u);

  // ToF-corroborated obstacle at 175mm (1020us) with ToF=210mm -> blocks forward!
  assert(UltrasonicFilter::evaluateFrontBlock(us_f, true, 210u, RoverConfig::FRONT_US_STOP_MM, 0.0f, 300));

  // Actively approaching obstacle inside floor band -> range_rate drops below -65 mm/s -> blocks!
  us_f.onEcho(990u, 700u);   // ~170mm
  us_f.onEcho(840u, 800u);   // ~144mm
  us_f.onEcho(730u, 900u);   // ~125mm
  assert(us_f.range_rate_mmps < -65.0f);
  assert(UltrasonicFilter::evaluateFrontBlock(us_f, true, 1400u, RoverConfig::FRONT_US_STOP_MM, 0.0f, 350));

  // Real <105mm close obstacle -> hard-blocks front & rear immediately
  us_r.onEcho(525u, 700u);  // ~90mm
  us_r.onEcho(525u, 800u);  // ~90mm -> 2 consecutive shifted echoes bypass single-spike gate
  us_r.onEcho(525u, 900u);
  assert(us_r.dist_mm < RoverConfig::REAR_US_HARD_STOP_MM);
  assert(UltrasonicFilter::evaluateRearBlock(us_r, true, RoverConfig::REAR_GUARD_STOP_MM, 0.0f, 0));

  printf("PASS testUltrasonicFloorClutterRejection\n");
}

void testThreeTierOdometryFusion() {
  const float wheel_sep = 0.136f;
  const float mpt = 0.01021f;

  // Tier 1: healthy dual encoders
  OdometryFusion::State st;
  st.reset();
  OdometryFusion::Input in{};
  in.dt_sec = 0.02f;
  in.meters_per_tick = mpt;
  in.wheel_sep_m = wheel_sep;
  in.applied_left_pm = 450;
  in.applied_right_pm = 450;
  in.imu_ok = true;
  in.imu_yaw_rad = 0.0f;
  in.gyro_z_radps = 0.0f;
  in.d_left_ticks = 2;
  in.d_right_ticks = 2;
  auto out = st.step(in);
  assert(out.active_tier == 1u);
  assert(fabsf(out.ds_center_m - 2.0f * mpt) < 1e-4f);

  // Tier 2A: Left encoder dies mid-drive (>420ms with right ticking) -> auto rigid-body gyro inference
  in.d_left_ticks = 0;
  in.d_right_ticks = 3;
  in.imu_yaw_rad = 0.10f;
  in.gyro_z_radps = 0.50f;
  for (int i = 0; i < 25; ++i) {
    in.imu_yaw_rad += 0.01f;
    out = st.step(in);
  }
  assert(out.left_fault && !out.right_fault);
  assert(out.active_tier == 2u);
  const float expected_ds_r = 3.0f * mpt - 0.5f * wheel_sep * 0.01f;
  assert(fabsf(out.ds_center_m - expected_ds_r) < 1e-4f);

  // Tier 2B: Fresh state where right encoder dies -> uses left + 0.5 * W * d_yaw
  st.reset();
  in.d_left_ticks = 2;
  in.d_right_ticks = 2;
  in.imu_yaw_rad = 0.0f;
  st.step(in);
  in.d_right_ticks = 0;
  in.d_left_ticks = 3;
  in.gyro_z_radps = -0.50f;
  for (int i = 0; i < 25; ++i) {
    in.imu_yaw_rad -= 0.01f;
    out = st.step(in);
  }
  assert(out.right_fault && !out.left_fault);
  assert(out.active_tier == 2u);
  const float expected_ds_l = 3.0f * mpt + 0.5f * wheel_sep * (-0.01f);
  assert(fabsf(out.ds_center_m - expected_ds_l) < 1e-4f);

  // Kill left encoder while IMU confirms motion -> both encoders now faulted -> enters Tier 3
  in.d_left_ticks = 0;
  in.d_right_ticks = 0;
  in.gyro_z_radps = 0.45f;
  for (int i = 0; i < 25; ++i) {
    out = st.step(in);
  }
  assert(out.both_fault);
  assert(out.active_tier == 3u);

  // Tier 3A: Both encoders dead & IMU+ToF stationary -> freezes motion (no phantom wall drift!)
  in.gyro_z_radps = 0.0f;
  in.accel_x_mps2 = 0.0f;
  in.accel_y_mps2 = 0.0f;
  in.tof_ok = true;
  in.tof_min_front_mm = 1000u;
  for (int i = 0; i < 10; ++i) {
    out = st.step(in);
  }
  assert(out.both_fault);
  assert(out.active_tier == 3u);
  assert(out.motion_frozen);
  assert(fabsf(out.ds_center_m) < 1e-6f);

  // Tier 3B: Both dead while moving toward wall (ToF shrinks 10mm/step, IMU vibrates) -> positive fused motion
  in.accel_x_mps2 = 0.8f;
  in.tof_min_front_mm = 990u;
  out = st.step(in);
  assert(!out.motion_frozen);
  assert(out.ds_center_m > 0.001f);

  printf("PASS testThreeTierOdometryFusion\n");
}

void testBioNavZeroHiccupAndAnimalCuriosity() {
  LocalMap2D map;
  map.reset(0.0f, 0.0f);
  // Seed two equally clear corridors (+90 deg North/Left and -90 deg South/Right),
  // then mark -90 deg (0, -0.5m) as already visited -> rover prefers unvisited +90 deg!
  for (int i = 1; i <= 15; ++i) {
    const float r = static_cast<float>(i) * 0.10f;
    map.setCellWorldForTest(0.0f, r, LocalMap2D::FREE_THRESH - 5);
    map.setCellWorldForTest(0.0f, -r, LocalMap2D::FREE_THRESH - 5);
  }
  map.markVisited(0.0f, -0.50f, 60u);
  map.markVisited(0.0f, -0.70f, 60u);
  const CorridorScoreResult novelty = map.scoreBestCorridor(0.0f, 0.0f, 0.0f, 0.45f);
  assert(novelty.found_clear);
  assert(sinf(novelty.best_yaw_rad) > 0.5f);  // Strongly prefers unvisited +Y corridor

  // Smooth obstacle arcing: obstacle on right side -> steers cleanly left with BOTH wheels >= +85 (no 160ms reverse deadtime!)
  BioNav::State nav;
  nav.reset();
  BioNav::Input bin{};
  bin.dt_sec = 0.02f;
  bin.base_fwd_pm = 520.0f;
  bin.max_cap_pm = 580.0f;
  bin.scurve_kp = 0.85f;
  bin.stop_mm = 250u;
  bin.imu_ok = true;
  bin.yaw_rad = 0.0f;
  bin.map = &map;

  uint16_t cols_right_obs[8] = {1500u, 1450u, 1200u, 700u, 450u, 410u, 420u, 440u};
  memcpy(bin.col_min_mm, cols_right_obs, sizeof(cols_right_obs));
  bin.min_front_mm = 410u;
  bin.left_clear_mm = 1500u;
  bin.right_clear_mm = 420u;

  for (int k = 0; k < 25; ++k) {
    bin.now_ms = 1000u + static_cast<uint32_t>(k * 20);
    const BioNav::Output out = nav.step(bin);
    assert(out.right_pm > out.left_pm);  // Turning CCW (left)
    if (k >= 5) {
      assert(out.left_pm >= 85 && out.right_pm >= 85);  // Zero negative zero-crossings -> ZERO hiccups!
    }
  }
  assert(nav.commit_dir > 0.0f);  // Locked left turn commitment

  // Even if right/left jitters slightly inside commit window, keeps turning left without dithering
  uint16_t cols_jitter[8] = {900u, 880u, 850u, 480u, 480u, 860u, 910u, 930u};
  memcpy(bin.col_min_mm, cols_jitter, sizeof(cols_jitter));
  bin.left_clear_mm = 880u;
  bin.right_clear_mm = 900u;
  bin.now_ms = 1600u;  // Within 900ms commit window
  const BioNav::Output jout = nav.step(bin);
  assert(jout.right_pm > jout.left_pm);

  printf("PASS testBioNavZeroHiccupAndAnimalCuriosity\n");
}

void testBackEmfPowerEnvelopePreventsStallBrownout() {
  MotorRampMath::DualRampState ramp;
  ramp.reset();
  bool hw_brake = false;

  // Full throttle (850 permille) slammed at standstill (wheel_speed_mps = 0.0) -> capped <= 590 (no stall brownout!)
  for (uint32_t t = 100u; t <= 700u; t += 10u) {
    ramp.step(850.0f, 850.0f, 850.0f, 0.01f, t, false, hw_brake, 0u, 0.0f);
  }
  assert(ramp.left <= 590.5f && ramp.right <= 590.5f);
  assert(ramp.left >= 550.0f);

  // As real wheel speed builds back-EMF (0.55 m/s), controller unlocks full 850 permille!
  for (uint32_t t = 710u; t <= 1200u; t += 10u) {
    ramp.step(850.0f, 850.0f, 850.0f, 0.01f, t, false, hw_brake, 0u, 0.55f);
  }
  assert(ramp.left > 750.0f && ramp.right > 750.0f);

  // If rover hits carpet/wall and wheels stall to 0.0 m/s, envelope retracts back down <= 590 permille!
  for (uint32_t t = 1210u; t <= 1600u; t += 10u) {
    ramp.step(850.0f, 850.0f, 850.0f, 0.01f, t, false, hw_brake, 0u, 0.0f);
  }
  assert(ramp.left <= 595.0f && ramp.right <= 595.0f);

  printf("PASS testBackEmfPowerEnvelopePreventsStallBrownout\n");
}

void testSlipFreezeStopsPhantomOdomAndOpenRoomCasterStuck() {
  AutoEscape::CasterStuckMonitor mon;
  mon.reset();
  OdometryFusion::State odom;
  odom.reset();

  // Open room (>3.5m -> valid ToF columns = 0, cols = 4000mm), high wheel slip & vibration
  uint16_t open_cols[8] = {4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u, 4000u};
  bool rollback = false;
  bool stuck_fired = false;
  bool froze_early = false;
  float ck_x = 0.0f, ck_y = 0.0f;
  float x = 2.0f, y = 1.0f;

  for (uint32_t t = 100u; t <= 700u; t += 20u) {
    const float sign = ((t / 20u) % 2u == 0u) ? 1.0f : -1.0f;
    OdometryFusion::Input oin{};
    oin.dt_sec = 0.02f;
    oin.d_left_ticks = 2;
    oin.d_right_ticks = 2;
    oin.applied_left_pm = 520;
    oin.applied_right_pm = 520;
    oin.imu_ok = true;
    oin.imu_yaw_rad = 0.02f * sign;
    oin.gyro_z_radps = 0.25f * sign;
    oin.external_slip_freeze = mon.isSlipSuspected();
    const auto oout = odom.step(oin);
    if (mon.isSlipSuspected()) {
      assert(oout.motion_frozen);
      assert(fabsf(oout.ds_center_m) < 1e-6f);
      froze_early = true;
    } else if (t > 100u) {
      x += oout.ds_center_m;
    }
    if (mon.update(t, 0.02f, true, 0.45f * sign, -0.45f * sign, oin.gyro_z_radps,
                   1.0f, 0.0f, 0.0f, 0.0f,
                   x, y, oin.imu_yaw_rad,
                   520, 520, true, true, 0.25f, oout.ds_center_m, 0.0f,
                   true, open_cols, true, 900u, true, 900u,
                   rollback, ck_x, ck_y)) {
      stuck_fired = true;
      break;
    }
  }
  assert(froze_early);
  assert(stuck_fired && rollback);
  assert(fabsf(ck_x - 2.0f) < 1e-4f);

  printf("PASS testSlipFreezeStopsPhantomOdomAndOpenRoomCasterStuck\n");
}

void testCasterWiggleReverseAndReassessment() {
  LocalMap2D map;
  map.reset(0.0f, 0.0f);
  // Seed wide open space at +90 deg (left) vs blocked right side so reassessment steers left
  for (int i = 1; i <= 14; ++i) {
    map.setCellWorldForTest(0.0f, static_cast<float>(i) * 0.10f, LocalMap2D::FREE_THRESH - 5);
    map.setCellWorldForTest(0.40f, -static_cast<float>(i) * 0.10f, LocalMap2D::OCC_THRESH + 10);
  }

  AutoEscape::State esc;
  esc.reset();
  AutoEscape::Input in{};
  in.dt_sec = 0.02f;
  in.imu_ok = true;
  in.enc_alive = true;
  in.min_front_mm = 900u;
  in.left_clear_mm = 900u;
  in.right_clear_mm = 300u;
  in.stop_mm = 250u;
  in.max_cap = 580.0f;
  in.rear_ok = true;
  in.rear_mm = 900u;
  in.map = &map;

  int16_t ol = 0, or_ = 0;
  bool ob = false;
  in.now_ms = 1000u;
  in.caster_stuck = true;
  assert(esc.step(in, ol, or_, ob));
  assert(esc.phase == AutoEscape::Phase::COAST);
  assert(map.getCellWorld(0.16f, 0.0f) >= LocalMap2D::OCC_THRESH);
  assert(map.getCellWorld(0.24f, 0.0f) >= LocalMap2D::OCC_THRESH);

  // During 450ms caster reverse, left & right alternate slightly (< 0 on both!) to wiggle swivel caster free
  in.caster_stuck = false;
  in.now_ms = 1120u;
  assert(esc.step(in, ol, or_, ob));
  assert(esc.phase == AutoEscape::Phase::REVERSE);
  assert(ol < 0 && or_ < 0 && ol != or_);
  const int16_t diff1 = static_cast<int16_t>(ol - or_);

  in.now_ms = 1270u;  // Next 140ms wiggle half-cycle flips polarity
  assert(esc.step(in, ol, or_, ob));
  assert(ol < 0 && or_ < 0 && ol != or_);
  const int16_t diff2 = static_cast<int16_t>(ol - or_);
  assert((diff1 > 0 && diff2 < 0) || (diff1 < 0 && diff2 > 0));

  printf("PASS testCasterWiggleReverseAndReassessment\n");
}

void testBioNavHighSpeedScurve() {
  LocalMap2D map;
  map.reset(0.0f, 0.0f);

  BioNav::State nav;
  nav.reset();
  BioNav::Input bin{};
  bin.dt_sec = 0.02f;
  bin.base_fwd_pm = 740.0f;
  bin.max_cap_pm = 760.0f;
  bin.scurve_kp = 0.85f;
  bin.stop_mm = 250u;
  bin.imu_ok = true;
  bin.allow_curiosity = false;
  bin.map = &map;
  for (int c = 0; c < 8; ++c) bin.col_min_mm[c] = 2000u;
  bin.min_front_mm = 2000u;
  bin.left_clear_mm = 1800u;
  bin.right_clear_mm = 1800u;

  BioNav::Output out{};
  for (int k = 0; k < 40; ++k) {
    bin.now_ms = 1000u + static_cast<uint32_t>(k * 20);
    out = nav.step(bin);
  }
  assert(out.left_pm > 640 && out.right_pm > 640);

  // Smooth S-curve arc around right obstacle: responsive carving with inner wheel >= +110 (zero hiccup)
  bin.col_min_mm[5] = 750u;
  bin.col_min_mm[6] = 430u;
  bin.col_min_mm[7] = 380u;
  bin.min_front_mm = 430u;
  bin.left_clear_mm = 1650u;
  bin.right_clear_mm = 380u;
  for (int k = 0; k < 30; ++k) {
    bin.now_ms = 1820u + static_cast<uint32_t>(k * 20);
    out = nav.step(bin);
    assert(out.left_pm >= 110);
    assert(out.right_pm > out.left_pm);
  }

  printf("PASS testBioNavHighSpeedScurve\n");
}

void testS3OfflineWifiFailoverStateMachine() {
  NetworkFailover::State fsm;
  fsm.reset();

  NetworkFailover::Input in{};
  in.wifi_configured = true;
  in.wifi_connected = false;
  in.ota_active = false;
  in.tof_uploading = false;
  in.motors_safe = true;
  in.last_s3_rx_ms = 0u;

  // Before 4500ms boot grace, stay on ESP-NOW Ch 1
  in.now_ms = 3000u;
  assert(fsm.step(in) == NetworkFailover::Action::NONE);
  assert(fsm.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  // Wait while ToF firmware upload or heavy throttle is active
  in.now_ms = 5000u;
  in.tof_uploading = true;
  assert(fsm.step(in) == NetworkFailover::Action::NONE);
  in.tof_uploading = false;
  in.motors_safe = false;
  assert(fsm.step(in) == NetworkFailover::Action::NONE);

  // Once safe and S3 never answered by 5000ms -> connect Wi-Fi
  in.motors_safe = true;
  assert(fsm.step(in) == NetworkFailover::Action::START_WIFI);
  assert(fsm.phase == NetworkFailover::Phase::WIFI_CONNECTING);

  // Connected -> WIFI_ONLINE
  in.now_ms = 6200u;
  in.wifi_connected = true;
  assert(fsm.step(in) == NetworkFailover::Action::ON_WIFI_CONNECTED);
  assert(fsm.phase == NetworkFailover::Phase::WIFI_ONLINE);

  // Prolonged Wi-Fi dropout (> 8000ms) -> park ESP-NOW Ch 1
  in.wifi_connected = false;
  in.now_ms = 7000u;
  assert(fsm.step(in) == NetworkFailover::Action::NONE);
  in.now_ms = 15000u;
  assert(fsm.step(in) == NetworkFailover::Action::PARK_ESPNOW_CH1);
  assert(fsm.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  // Respect 10000ms backoff before retry, and stay on ESP-NOW if S3 came back
  in.last_s3_rx_ms = 24000u;
  in.now_ms = 26000u;
  assert(fsm.step(in) == NetworkFailover::Action::NONE);
  assert(fsm.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  // S3 goes offline again (>= 3500ms silent after backoff) -> auto-connect Wi-Fi
  in.now_ms = 27600u;
  assert(fsm.step(in) == NetworkFailover::Action::START_WIFI);
  assert(fsm.phase == NetworkFailover::Phase::WIFI_CONNECTING);

  // Handshake timeout (>= 12000ms) -> park ESP-NOW Ch 1
  in.now_ms = 39600u;
  assert(fsm.step(in) == NetworkFailover::Action::PARK_ESPNOW_CH1);
  assert(fsm.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  // If S3 reconnects while Wi-Fi is online -> turn Wi-Fi off & park ESP-NOW Ch 1 immediately
  in.last_s3_rx_ms = 39600u;
  in.now_ms = 55000u;
  assert(fsm.step(in) == NetworkFailover::Action::START_WIFI);
  assert(fsm.phase == NetworkFailover::Phase::WIFI_CONNECTING);
  in.now_ms = 56000u;
  in.wifi_connected = true;
  assert(fsm.step(in) == NetworkFailover::Action::ON_WIFI_CONNECTED);
  assert(fsm.phase == NetworkFailover::Phase::WIFI_ONLINE);
  in.last_s3_rx_ms = 56200u;
  in.now_ms = 56300u;
  assert(fsm.step(in) == NetworkFailover::Action::PARK_ESPNOW_CH1);
  assert(fsm.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  printf("PASS testS3OfflineWifiFailoverStateMachine\n");
}

void testSpinningInPlaceCasterJamAndArbitrationUnlock() {
  AutoEscape::CasterStuckMonitor mon;
  mon.reset();
  uint16_t cols[8] = {1150u, 1150u, 1150u, 1150u, 1150u, 1150u, 1150u, 1150u};
  bool triggered = false;
  bool rollback = false;
  float ckpt_x = 0.0f, ckpt_y = 0.0f;
  float fake_x = 0.50f, yaw = 0.0f;
  for (uint32_t t = 100u; t <= 900u; t += 20u) {
    yaw += 0.025f;  // spinning fast in place (>0.22 rad) despite straight forward command!
    if (t > 100u) {
      fake_x += 0.004f;
    }
    if (mon.update(t, 0.02f, true, 0.05f, 0.02f, 1.25f,
                   1.0f, 0.0f, 0.0f, 0.0f,
                   fake_x, 0.10f, yaw,
                   500, 500, true, true, 0.18f, 0.004f, 0.0f,
                   true, cols, true, 1100u, true, 1200u,
                   rollback, ckpt_x, ckpt_y)) {
      triggered = true;
      break;
    }
  }
  assert(mon.isSlipSuspected() || triggered);
  assert(triggered);
  assert(rollback);
  assert(fabsf(ckpt_x - 0.50f) < 1e-4f);

  // Planar optical-axis projection must map d=1000mm on both center and corner cells to x=1050mm (zero bowing)
  float px_c = 0.0f, py_c = 0.0f, pz_c = 0.0f, ph_c = 0.0f;
  float px_k = 0.0f, py_k = 0.0f, pz_k = 0.0f, ph_k = 0.0f;
  assert(TofProjection::projectCell(8, 3, 3, 1000u, 0.0f, px_c, py_c, pz_c, ph_c));
  assert(TofProjection::projectCell(8, 0, 0, 1000u, 0.0f, px_k, py_k, pz_k, ph_k));
  assert(fabsf(px_c - 1050.0f) < 1.0f);
  assert(fabsf(px_k - 1050.0f) < 1.0f);

  // Dashboard sets E-STOP; S3 clear edge + mode change must immediately unlock rover functions!
  RoverArbitration::ArbiterState arb;
  const uint8_t mac[6] = {0x44, 0x1B, 0xF6, 0x85, 0xE0, 0x18};
  arb.init(false, mac);
  PcToRoverCmd pc{};
  pc.mode = MODE_ESTOP;
  pc.cmd_flags = CMD_FLAG_ESTOP;
  arb.applyPcCmd(pc, 100);
  assert(arb.cmd.estop_latched);

  S3ToRoverCmd s3{};
  s3.magic = ROVER2WD_ESPNOW_MAGIC;
  s3.pkt_type = PKT_ESPNOW_S3_CMD;
  s3.mode = MODE_ESTOP;
  s3.flags = S3_FLAG_ESTOP;
  arb.applyS3Cmd(s3, mac, 120);
  s3.mode = MODE_MANUAL;
  s3.flags = 0;
  arb.applyS3Cmd(s3, mac, 150);
  assert(!arb.cmd.estop_latched);
  assert(arb.cmd.requested_mode == MODE_MANUAL);

  printf("PASS testSpinningInPlaceCasterJamAndArbitrationUnlock\n");
}

void testBidirectionalAlternatingModeSwitchAndFailoverAbort() {
  RoverArbitration::ArbiterState arb;
  const uint8_t mac[6] = {0x44, 0x1B, 0xF6, 0x85, 0xE0, 0x18};
  arb.init(false, mac);

  // S3 sets SCURVE first; PC's VERY FIRST command with CMD_FLAG_EXPLICIT_MODE must win!
  S3ToRoverCmd s3{};
  s3.magic = ROVER2WD_ESPNOW_MAGIC;
  s3.pkt_type = PKT_ESPNOW_S3_CMD;
  s3.mode = MODE_HIGH_SPEED_SCURVE;
  s3.reserved = S3_RESV_MODE_EXPLICIT;
  arb.applyS3Cmd(s3, mac, 100);
  assert(arb.cmd.requested_mode == MODE_HIGH_SPEED_SCURVE);

  PcToRoverCmd pc{};
  pc.sof0 = ROVER2WD_SOF0;
  pc.sof1 = ROVER2WD_SOF1;
  pc.pkt_type = PKT_PC_TO_ROVER_CMD;
  pc.version = ROVER2WD_PROTO_VERSION;
  pc.mode = MODE_AUTO_MAP;
  pc.cmd_flags = CMD_FLAG_EXPLICIT_MODE;
  arb.applyPcCmd(pc, 140);
  assert(arb.cmd.requested_mode == MODE_AUTO_MAP);

  // S3 explicitly selects SCURVE (same mode S3 had previously!) -> must STILL succeed!
  s3.mode = MODE_HIGH_SPEED_SCURVE;
  s3.reserved = S3_RESV_MODE_EXPLICIT;
  arb.applyS3Cmd(s3, mac, 180);
  assert(arb.cmd.requested_mode == MODE_HIGH_SPEED_SCURVE);

  // PC explicitly re-selects AUTO_MAP (same mode PC had previously!) -> must STILL succeed!
  pc.mode = MODE_AUTO_MAP;
  pc.cmd_flags = CMD_FLAG_EXPLICIT_MODE;
  arb.applyPcCmd(pc, 220);
  assert(arb.cmd.requested_mode == MODE_AUTO_MAP);

  // Motor ramp under Wi-Fi handshake must immediately park back to ESP-NOW to prevent RF+motor brownout
  NetworkFailover::State nf;
  nf.reset();
  NetworkFailover::Input nfin{};
  nfin.wifi_configured = true;
  nfin.motors_safe = true;
  nfin.now_ms = 5000u;
  assert(nf.step(nfin) == NetworkFailover::Action::START_WIFI);
  nfin.motors_safe = false;
  nfin.now_ms = 5200u;
  assert(nf.step(nfin) == NetworkFailover::Action::PARK_ESPNOW_CH1);
  assert(nf.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY);

  printf("PASS testBidirectionalAlternatingModeSwitchAndFailoverAbort\n");
}

void testAnimalisticBehaviorReflexesAndSafety() {
  BioNav::State bio;
  AnimalBehavior::State st;

  auto baseIn = [&](uint32_t t_ms) {
    AnimalBehavior::Input in{};
    in.now_ms = t_ms;
    in.dt_sec = 0.02f;
    in.tof_ok = true;
    for (int c = 0; c < 8; ++c) in.col_min_mm[c] = 1400u;
    in.min_front_mm = 1400u;
    in.left_clear_mm = 1200u;
    in.right_clear_mm = 1200u;
    in.imu_ok = true;
    in.max_cap_pm = 480.0f;
    return in;
  };

  // 1) Curious motion tracking steers left toward target and happy-wiggles when close
  st.reset(100u);
  bio.reset();
  st.step(baseIn(100u), bio);
  auto in1 = baseIn(120u);
  in1.col_min_mm[0] = 750u;
  in1.col_min_mm[1] = 750u;
  in1.min_front_mm = 750u;
  st.step(in1, bio);
  auto in2 = baseIn(140u);
  in2.col_min_mm[0] = 750u;
  in2.col_min_mm[1] = 750u;
  in2.min_front_mm = 750u;
  auto out = st.step(in2, bio);
  assert(out.mood == AnimalBehavior::Mood::CURIOUS_APPROACH);
  assert(out.right_pm > out.left_pm);

  auto in3 = in2;
  in3.dt_sec = 0.05f;
  in3.col_min_mm[0] = 540u;
  in3.col_min_mm[1] = 540u;
  for (uint32_t step = 0; step < 6u; ++step) {
    in3.now_ms = 190u + step * 50u;
    in3.min_front_mm = 540u;
    out = st.step(in3, bio);
  }
  for (uint32_t d = 525u; d >= 345u; d -= 15u) {
    in3.now_ms += 50u;
    in3.col_min_mm[0] = static_cast<uint16_t>(d);
    in3.col_min_mm[1] = static_cast<uint16_t>(d);
    in3.min_front_mm = static_cast<uint16_t>(d);
    out = st.step(in3, bio);
    if (out.mood == AnimalBehavior::Mood::HAPPY_WIGGLE) break;
  }
  assert(out.mood == AnimalBehavior::Mood::HAPPY_WIGGLE);

  auto w1 = in3;
  w1.now_ms = in3.now_ms + 40u;
  auto ow1 = st.step(w1, bio);
  auto w2 = in3;
  w2.now_ms = in3.now_ms + 440u;
  auto ow2 = st.step(w2, bio);
  assert(ow1.mood == AnimalBehavior::Mood::HAPPY_WIGGLE);
  assert(ow2.mood == AnimalBehavior::Mood::HAPPY_WIGGLE);
  assert((ow1.left_pm > 0 && ow2.left_pm < 0) || (ow1.left_pm < 0 && ow2.left_pm > 0));

  // 2) Startle hop reverses safely & clamps to >=0 when rear is blocked
  st.reset(1000u);
  bio.reset();
  auto s0 = baseIn(1000u);
  s0.min_front_mm = 800u;
  st.step(s0, bio);
  auto s1 = baseIn(1020u);
  s1.min_front_mm = 180u;
  auto os1 = st.step(s1, bio);
  assert(os1.mood == AnimalBehavior::Mood::STARTLE_HOP);
  assert(os1.left_pm < 0 && os1.right_pm < 0);
  auto s2 = s1;
  s2.now_ms = 1040u;
  s2.rear_blocked = true;
  auto os2 = st.step(s2, bio);
  assert(os2.left_pm >= 0 && os2.right_pm >= 0);

  // 3) Rear ambush triggers spin to face rear approach
  st.reset(2000u);
  bio.reset();
  st.step(baseIn(2000u), bio);
  auto r1 = baseIn(2020u);
  r1.rear_ok = true;
  r1.rear_mm = 220u;
  auto or1 = st.step(r1, bio);
  assert(or1.mood == AnimalBehavior::Mood::REAR_FLINCH);
  assert(or1.left_pm != 0 && or1.left_pm == -or1.right_pm);

  // 4) Steep tilt triggers PICKED_UP_FREEZE and cuts motors
  st.reset(3000u);
  bio.reset();
  for (uint32_t t = 3000u; t <= 3220u; t += 20u) {
    auto p = baseIn(t);
    p.roll_deg = 34.0f;
    out = st.step(p, bio);
  }
  assert(out.mood == AnimalBehavior::Mood::PICKED_UP_FREEZE);
  assert(out.left_pm == 0 && out.right_pm == 0);

  // 5) Low energy rests and wakes immediately on hand motion
  st.reset(4000u);
  bio.reset();
  st.step(baseIn(4000u), bio);
  st.energy = 0.10f;
  auto n1 = baseIn(4020u);
  auto on1 = st.step(n1, bio);
  assert(on1.mood == AnimalBehavior::Mood::REST_NAP);
  assert(on1.left_pm == 0 && on1.right_pm == 0);
  auto n2 = baseIn(4040u);
  n2.col_min_mm[3] = 800u;
  n2.min_front_mm = 800u;
  auto on2 = st.step(n2, bio);
  assert(on2.mood == AnimalBehavior::Mood::CURIOUS_APPROACH);

  printf("PASS testAnimalisticBehaviorReflexesAndSafety\n");
}

}  // namespace

int main() {
  testTofGroundProjectionAllPitches();
  test2DMapMemoryAnd360HeadingSelection();
  testRearVl53l0xReverseGuardAndStuckEscape();
  testYawContinuityAndMagCalibration();
  testPcS3SourceArbitration();
  testFrontCasterStuckDetector();
  testBrownoutRampAndStagger();
  testDualAlternatingUltrasonics();
  testUltrasonicFloorClutterRejection();
  testThreeTierOdometryFusion();
  testBioNavZeroHiccupAndAnimalCuriosity();
  testBackEmfPowerEnvelopePreventsStallBrownout();
  testSlipFreezeStopsPhantomOdomAndOpenRoomCasterStuck();
  testCasterWiggleReverseAndReassessment();
  testBioNavHighSpeedScurve();
  testS3OfflineWifiFailoverStateMachine();
  testSpinningInPlaceCasterJamAndArbitrationUnlock();
  testBidirectionalAlternatingModeSwitchAndFailoverAbort();
  testAnimalisticBehaviorReflexesAndSafety();
  printf("ALL_ROVER_FW_UNIT_TESTS_PASSED\n");
  return 0;
}
