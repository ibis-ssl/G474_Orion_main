// 実際のyawFilterとthetaControlを、センサ入力だけ置換して回帰検証する。
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "control_theta.h"
#include "icm20602_spi.h"
#include "util.h"

static float gyro_dps;
static system_t sys;
static debug_t debug;
static imu_t imu;
static RobotCommandV2 command;
static connection_t connection;

float ICM20602_normAngle(float degrees)
{
  while (degrees < -180.0f) degrees += 360.0f;
  while (degrees >= 180.0f) degrees -= 360.0f;
  return degrees;
}

void ICM20602_read_IMU_data(float dt, float * yaw)
{
  *yaw = ICM20602_normAngle(*yaw + gyro_dps * dt);
}

static void requireNear(float actual, float expected, float tolerance, const char * label)
{
  if (!isfinite(actual) || fabsf(actual - expected) > tolerance) {
    fprintf(stderr, "%s: actual=%.9g expected=%.9g tolerance=%.9g\n", label, actual, expected, tolerance);
    exit(1);
  }
}

static void tick(uint32_t command_age_ms)
{
  sys.system_time_ms += 2U;
  connection.latest_ai_cmd_update_time = sys.system_time_ms - command_age_ms;
  yawFilter(&sys, &debug, &imu, &command, &connection);
}

static void setInitialAngle(float degrees)
{
  imu.yaw_deg = degrees;
  imu.yaw_rad = degrees * (float)(M_PI / 180.0);
}

static void warmStationaryWindow(void)
{
  command.is_vision_available = false;
  for (int i = 0; i < 249; i++) tick(0);
  command.is_vision_available = true;
}

static void snap(float degrees)
{
  warmStationaryWindow();
  command.vision_global_theta = degrees * (float)(M_PI / 180.0);
  tick(0);
  requireNear(imu.yaw_deg, degrees, .0001f, "symmetric stationary snap");
  requireNear(imu.yaw_rate_rad_s, 0, .00001f, "snap must not create gyro rate");
  target_t target = {0};
  command.target_global_theta = command.vision_global_theta;
  command.angular_velocity_limit = 0;
  thetaControl(&command, &imu, &target);
  requireNear(target.yaw_rps_drag, 0, .0001f, "snap must not create damping output");
}

static void threshold(float degrees)
{
  warmStationaryWindow();
  command.vision_global_theta = degrees * (float)(M_PI / 180.0);
  tick(0);
  float expected = fabsf(degrees) > 10 ? degrees : degrees * .001f;
  requireNear(imu.yaw_deg, expected, .0001f, "10 degree threshold");
}

static void wrap(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    command.is_vision_available = false;
    setInitialAngle(sign * 179.95f);
    gyro_dps = sign * 50.0f;
    tick(0);
    requireNear(imu.yaw_rate_rad_s, gyro_dps * (float)(M_PI / 180.0), .0005f, "gyro rate across angle wrap");
    target_t target = {0};
    command.target_global_theta = imu.yaw_rad;
    command.angular_velocity_limit = 0;
    thetaControl(&command, &imu, &target);
    requireNear(target.yaw_rps_drag, -40.0f * gyro_dps * (float)(M_PI / 180.0), .02f, "wrap damping");
  }
}

static void shortest(void)
{
  setInitialAngle(179);
  warmStationaryWindow();
  command.vision_global_theta = -179 * (float)(M_PI / 180.0);
  tick(0);
  requireNear(imu.yaw_deg, 179.002f, .0001f, "shortest error at wrap is below snap threshold");
}

static void guards(void)
{
  warmStationaryWindow();
  command.vision_global_theta = 30 * (float)(M_PI / 180.0);
  command.elapsed_time_ms_since_last_vision = 501;
  for (int i = 0; i < 1000; i++) tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "stale vision rejected");
  command.elapsed_time_ms_since_last_vision = 300;
  command.latency_time_ms = 100;
  tick(101);
  requireNear(imu.yaw_deg, 0, .00001f, "total age above limit rejected");
  command.latency_time_ms = command.elapsed_time_ms_since_last_vision = 0;
  tick(UINT32_MAX);
  requireNear(imu.yaw_deg, 0, .00001f, "age addition overflow rejected");
  connection.connected_ai = false;
  tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "AI disconnect rejected");
  connection.connected_ai = true;
  connection.connected_cm4 = false;
  tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "CM4 disconnect rejected");
  connection.connected_cm4 = true;
  command.latency_time_ms = 100;
  command.elapsed_time_ms_since_last_vision = 300;
  tick(100);
  requireNear(imu.yaw_deg, .03f, .00001f, "exactly 500 ms accepted");
}

static void startup(void)
{
  command.is_vision_available = true;
  command.latency_time_ms = 100;
  command.vision_global_theta = 30 * (float)(M_PI / 180.0);
  for (int i = 0; i < 49; i++) tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "insufficient history rejected");
  tick(0);
  requireNear(imu.yaw_deg, .03f, .00001f, "history becomes available");
}

static void latencyCheck(void)
{
  warmStationaryWindow();
  debug.latency_check.enabled = true;
  command.vision_global_theta = -30 * (float)(M_PI / 180.0);
  tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "latency check blocks stationary snap");
  command.is_vision_available = false;
  sys.main_mode = MAIN_MODE_CMD_DEBUG_MODE;
  command.target_global_theta = 1;
  tick(0);
  requireNear(imu.yaw_deg, 0, .00001f, "latency check blocks debug correction");
}

static void rotating(float speed, uint32_t age_ms)
{
  gyro_dps = speed;
  command.is_vision_available = true;
  command.latency_time_ms = age_ms;
  float worst_error = 0;
  for (int i = 1; i <= 15000; i++) {
    double now_deg = speed * i * .002;
    command.vision_global_theta = (float)remainder((now_deg - speed * age_ms * .001) * M_PI / 180.0, 2 * M_PI);
    tick(0);
    float error = getAngleDiff(imu.yaw_rad, (float)remainder(now_deg * M_PI / 180.0, 2 * M_PI));
    if (fabsf(error) > worst_error) worst_error = fabsf(error);
    requireNear(imu.yaw_rate_rad_s, speed * (float)(M_PI / 180.0), .002f, "rotation rate excludes correction");
  }
  requireNear(worst_error, 0, .0015f, "delayed vision during rotation and history wrap");
}

static void changingRotation(void)
{
  static double positions[15001];
  command.is_vision_available = true;
  sys.system_time_ms = UINT32_MAX - 100U;
  float worst_error = 0;
  for (int i = 1; i <= 15000; i++) {
    gyro_dps = 600 * sinf(i * .013f) + 200 * cosf(i * .021f);
    positions[i] = positions[i - 1] + gyro_dps * .002;
    unsigned age = (unsigned)(i / 97) % 501;
    unsigned cycles = age / 2;
    command.is_vision_available = i > (int)cycles + 1;
    command.latency_time_ms = age / 3;
    command.elapsed_time_ms_since_last_vision = age / 3;
    unsigned command_age = age - 2 * (age / 3);
    if (command.is_vision_available) {
      double past = positions[i - cycles];
      if (age % 2) past -= .5 * (positions[i - cycles] - positions[i - cycles - 1]);
      command.vision_global_theta = (float)remainder(past * M_PI / 180.0, 2 * M_PI);
    }
    tick(command_age);
    float error = getAngleDiff(imu.yaw_rad, (float)remainder(positions[i] * M_PI / 180.0, 2 * M_PI));
    if (fabsf(error) > worst_error) worst_error = fabsf(error);
  }
  requireNear(worst_error, 0, .0015f, "changing rotation, varying split age, and uint32 clock wrap");
}

int main(int argc, char ** argv)
{
  if (argc != 2) return 2;
  connection.connected_ai = connection.connected_cm4 = true;
  if (strcmp(argv[1], "snap_positive") == 0) snap(30);
  else if (strcmp(argv[1], "snap_negative") == 0) snap(-30);
  else if (strcmp(argv[1], "below_positive") == 0) threshold(9.9f);
  else if (strcmp(argv[1], "below_negative") == 0) threshold(-9.9f);
  else if (strcmp(argv[1], "above_positive") == 0) threshold(10.1f);
  else if (strcmp(argv[1], "above_negative") == 0) threshold(-10.1f);
  else if (strcmp(argv[1], "one_degree") == 0) threshold(1);
  else if (strcmp(argv[1], "wrap") == 0) wrap();
  else if (strcmp(argv[1], "shortest") == 0) shortest();
  else if (strcmp(argv[1], "guards") == 0) guards();
  else if (strcmp(argv[1], "startup") == 0) startup();
  else if (strcmp(argv[1], "latency_check") == 0) latencyCheck();
  else if (strcmp(argv[1], "rotate_positive") == 0) rotating(90, 100);
  else if (strcmp(argv[1], "rotate_negative_fractional") == 0) rotating(-90, 101);
  else if (strcmp(argv[1], "rotate_full_history") == 0) rotating(1000, 500);
  else if (strcmp(argv[1], "rotate_full_history_negative") == 0) rotating(-1000, 500);
  else if (strcmp(argv[1], "changing_rotation") == 0) changingRotation();
  else return 2;
  return 0;
}
