// ジャイロとVisionによる姿勢推定、観測遅延の補償、目標方位への旋回制御を担当する。
#include "control_theta.h"

#include <math.h>
#include <stdint.h>

#include "icm20602_spi.h"
#include "util.h"

// 0.35sで180度反転できる程度
// ave : 3* M_PI (9.42) rad/s  / max : 6 * M_PI(18.84) rad/s
// 0.35sで6*M_PI rpsに達する = 53.8 rad/ss
void thetaControl(RobotCommandV2 * ai_cmd, imu_t * imu, target_t * target)
{
  const float RORATION_RADIAN_PER_SEC_SEC = 8 * 2 * M_PI;  // rev /s^2 -> rad / s^2
  float max_additional_speed_per_cycle = RORATION_RADIAN_PER_SEC_SEC / MAIN_LOOP_CYCLE;

  float angle_diff = getAngleDiff(ai_cmd->target_global_theta, imu->yaw_rad);

  // 目標角度近くでは立ち上がりを緩やかにする
  const float LOW_ACCEL_ZONE_RADIAN = 10 * M_PI / 180;  // deg -> rad
  if (fabsf(angle_diff) < LOW_ACCEL_ZONE_RADIAN) {
    max_additional_speed_per_cycle /= 2;
  }

  // 不感帯設定
  if (fabsf(angle_diff) < THETA_CONTROL_DEAD_ZONE_RADIAN) {
    angle_diff = 0;
  } else {
    if (angle_diff > 0) {
      angle_diff -= THETA_CONTROL_DEAD_ZONE_RADIAN;
    } else {
      angle_diff += THETA_CONTROL_DEAD_ZONE_RADIAN;
    }
  }

  // 2ax = v^2 -> v = √(2ax)
  float temp_tar_rps = sqrtf(fabsf(2 * angle_diff * RORATION_RADIAN_PER_SEC_SEC));
  temp_tar_rps = copysignf(temp_tar_rps, angle_diff);

  float temp_yaw_rps = clampSize(temp_tar_rps, ai_cmd->angular_velocity_limit);

  // 立ち下がりは目標角度との差によって連続になるが、立ち上がりはそうではないので角加速度で制限する
  float yaw_rps_diff = temp_yaw_rps - target->yaw_rps;
  if (yaw_rps_diff * temp_yaw_rps > 0) {                                                  //符号が同じ場合のみ(=反転時を排除)
    if (fabsf(yaw_rps_diff) > fabsf(target->yaw_rps) + max_additional_speed_per_cycle) {  //加速時のみ適用
      yaw_rps_diff = clampSize(yaw_rps_diff, max_additional_speed_per_cycle);
    }
  }
  target->yaw_rps += yaw_rps_diff;

  // 旋回方向のみの減衰項
  const float YAW_IMU_DRAG_GAIN = 40;  // 旋回減衰(:IMU) 80だと振動する
  target->yaw_rps_drag = -YAW_IMU_DRAG_GAIN * (imu->yaw_rate_rad_s - target->yaw_rps);
}

// 500 msと補間用の1サンプルを保持する。履歴は累積回転量なので参照はO(1)。
#define GYRO_HISTORY_SIZE (256U)
#define GYRO_HISTORY_MASK (GYRO_HISTORY_SIZE - 1U)
#define YAW_CYCLE_MS (1000U / MAIN_LOOP_CYCLE)
#define DEG_TO_RAD_F (0.01745329251994329577f)
#define RAD_TO_DEG_F (57.295779513082320877f)

_Static_assert((GYRO_HISTORY_SIZE & GYRO_HISTORY_MASK) == 0U, "Gyro history must be a power of two");
_Static_assert(VISION_AGE_LIMIT_MS / YAW_CYCLE_MS + 2U <= GYRO_HISTORY_SIZE, "Gyro history is too short");

static float gyro_angle_history[GYRO_HISTORY_SIZE];
static uint32_t gyro_history_head;
static uint32_t gyro_history_count = 1U;  // 起動時刻の回転量0を含む。
static float stationary_rotation_deg;
static uint32_t stationary_cycles;

// 累積値を±1024度で折り返し、長時間動作によるfloat精度低下を防ぐ。
// センサ範囲±1000度/s・履歴500 msの回転量は、この半周期を超えない。
static float gyroHistoryDiff(float newer, float older)
{
  float delta = newer - older;
  if (delta > 1024.0f) delta -= 2048.0f;
  if (delta < -1024.0f) delta += 2048.0f;
  return delta;
}

static void recordGyroRotation(float rotation_deg)
{
  float accumulated = gyro_angle_history[gyro_history_head] + rotation_deg;
  if (accumulated >= 1024.0f) accumulated -= 2048.0f;
  if (accumulated < -1024.0f) accumulated += 2048.0f;
  gyro_history_head = (gyro_history_head + 1U) & GYRO_HISTORY_MASK;
  gyro_angle_history[gyro_history_head] = accumulated;
  if (gyro_history_count < GYRO_HISTORY_SIZE) gyro_history_count++;
}

static float gyroRotationSince(uint32_t age_ms)
{
  uint32_t cycles = age_ms / YAW_CYCLE_MS;
  uint32_t index = (gyro_history_head - cycles) & GYRO_HISTORY_MASK;
  float rotation = gyroHistoryDiff(gyro_angle_history[gyro_history_head], gyro_angle_history[index]);
  uint32_t remainder_ms = age_ms % YAW_CYCLE_MS;
  if (remainder_ms != 0U) {
    float partial = gyroHistoryDiff(gyro_angle_history[index], gyro_angle_history[(index - 1U) & GYRO_HISTORY_MASK]);
    rotation += partial * ((float)remainder_ms / YAW_CYCLE_MS);
  }
  return rotation;
}

void yawFilter(system_t * sys, debug_t * debug, imu_t * imu, RobotCommandV2 * ai_cmd, connection_t * conn)
{
  float previous_deg = imu->yaw_deg;
  ICM20602_read_IMU_data(1.0f / MAIN_LOOP_CYCLE, &imu->yaw_deg);
  float gyro_rotation_deg = getAngleDiff(imu->yaw_deg * DEG_TO_RAD_F, previous_deg * DEG_TO_RAD_F) * RAD_TO_DEG_F;
  imu->yaw_rate_rad_s = gyro_rotation_deg * (DEG_TO_RAD_F * MAIN_LOOP_CYCLE);
  recordGyroRotation(gyro_rotation_deg);

  // 停止判定にはジャイロによる実回転量だけを加算する。
  stationary_rotation_deg += fabsf(gyro_rotation_deg);
  bool stationary_window_end = ++stationary_cycles >= MAIN_LOOP_CYCLE / 2U;
  bool stationary = stationary_window_end && stationary_rotation_deg < 1.0f;
  if (stationary_window_end) {
    stationary_cycles = 0U;
    stationary_rotation_deg = 0.0f;
  }

  // 計測中は停止時の同期とデバッグ用の目標角補正も止める。
  if (!debug->latency_check.enabled) {
    uint32_t command_age_ms = sys->system_time_ms - conn->latest_ai_cmd_update_time;
    uint32_t observation_age_ms = (uint32_t)ai_cmd->latency_time_ms + ai_cmd->elapsed_time_ms_since_last_vision;
    // 各加算前にも範囲を確認し、古い時刻の加算によるuint32 overflowを避ける。
    if (conn->connected_ai && conn->connected_cm4 && ai_cmd->is_vision_available &&
        command_age_ms <= VISION_AGE_LIMIT_MS && observation_age_ms <= VISION_AGE_LIMIT_MS &&
        command_age_ms + observation_age_ms <= VISION_AGE_LIMIT_MS) {
      observation_age_ms += command_age_ms;
      uint32_t required_samples = (observation_age_ms + YAW_CYCLE_MS - 1U) / YAW_CYCLE_MS + 1U;
      if (gyro_history_count >= required_samples) {
        float vision_now_rad = ai_cmd->vision_global_theta + gyroRotationSince(observation_age_ms) * DEG_TO_RAD_F;
        float error_rad = getAngleDiff(imu->yaw_deg * DEG_TO_RAD_F, vision_now_rad);
        if (stationary && fabsf(error_rad) > 10.0f * DEG_TO_RAD_F) {
          imu->yaw_deg = vision_now_rad * RAD_TO_DEG_F;
        } else {
          imu->yaw_deg -= error_rad * (RAD_TO_DEG_F * 0.001f);
        }
      }
    } else if (sys->main_mode == MAIN_MODE_CMD_DEBUG_MODE && !ai_cmd->is_vision_available) {
      float error_rad = getAngleDiff(imu->yaw_deg * DEG_TO_RAD_F, ai_cmd->target_global_theta);
      imu->yaw_deg -= error_rad * (RAD_TO_DEG_F * 0.001f);
    }
  }

  // Vision補正で境界を通過した場合も、この周期内で表現範囲を揃える。
  imu->yaw_deg = ICM20602_normAngle(imu->yaw_deg);
  imu->yaw_rad = imu->yaw_deg * DEG_TO_RAD_F;
}
