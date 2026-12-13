// 動作モードごとの指令処理、走行・アクチュエータ制御、制御周期の診断記録を担当する。
#include <state_func.h>

#include "actuator.h"
#include "can_ibis.h"
#include "control_omni_angle.h"
#include "control_speed.h"
#include "control_theta.h"
#include "omni_wheel.h"
#include "robot_control.h"
#include "util.h"

static const float OUT_LIMIT_TEST = 20.0;             // テストはゆっくりなのであまり気にしない
static const float OMNI_OUTPUT_VOLTAGE_LIMIT = 60.0;  // ドライバ側で80に制限
// 80だと10m/sまで出せる
// 速度制限にはrobot_controlのSPEED_SCALAR_LIMITを使用する｡

static void captureDriveLog(
  debug_t * debug, const system_t * sys, const RobotCommandV2 * ai_cmd, const imu_t * imu, const accel_vector_t * acc_vel, const target_t * target, const output_t * output,
  const motor_t * motor, const can_raw_t * can_raw)
{
  drive_log_sample_t * const log = &debug->drive_log;

  debug->drive_log_sequence++;
  __DMB();

  log->time_ms = sys->system_time_ms;
  if (ai_cmd->control_mode == POLAR_VELOCITY_TARGET_MODE) {
    log->cmd_velocity_r = ai_cmd->mode_args.polar_velocity.target_global_velocity_r;
    log->cmd_velocity_theta = ai_cmd->mode_args.polar_velocity.target_global_velocity_theta;
  } else {
    log->cmd_velocity_r = 0.0f;
    log->cmd_velocity_theta = 0.0f;
  }

  for (int i = 0; i < 2; i++) {
    log->target_local_vel[i] = target->local_vel[i];
    log->target_local_vel_now[i] = target->local_vel_now[i];
    log->accel[i] = acc_vel->accel[i];
  }

  log->yaw_rad = imu->yaw_rad;
  log->yaw_rate = imu->yaw_rate_rad_s;
  log->target_yaw_rps = target->yaw_rps;
  log->yaw_rps_drag = target->yaw_rps_drag;
  log->angle_clear_stable_count = target->omni_angle_clear_stable_count;
  log->angle_clear_active = target->omni_angle_clear_active;
  log->rotation_angle_error = target->omni_rotation_angle_error;
  log->rotation_clear_step = target->omni_rotation_clear_step;

  for (int i = 0; i < 4; i++) {
    log->target_rps[i] = target->omni_angle[i].current_tar_rps;
    log->real_rps[i] = target->omni_angle[i].real_rps;
    log->motor_current_a[i] = can_raw->current[i];
    log->angle_diff[i] = target->omni_angle[i].diff;
    log->rps_diff[i] = target->omni_angle[i].rps_diff;
    log->kp_output[i] = target->omni_angle[i].kp_output;
    log->kd_output[i] = target->omni_angle[i].kd_output;
    log->ff_output[i] = target->omni_angle[i].ff_output;
    log->yaw_output[i] = target->omni_angle[i].yaw_output;
    log->motor_output[i] = output->motor_voltage[i];
    log->motor_rx_age_ms[i] = sys->system_time_ms - motor->latest_rx_time_ms[i];
  }

  __DMB();
  debug->drive_log_sequence++;
}

void motorTest(system_t * sys, output_t * output, omni_t * omni)
{
  const float OUT_MOVE_VEL = 5.0;
  const float OUT_SPIN_OMG = 20;
  if (swForwardPushed(sys->sw_adc_raw)) {
    output->velocity[0] = OUT_MOVE_VEL;
    output->velocity[1] = 0;
    output->omega = 0;
    omniMove(output, OUT_LIMIT_TEST);  // fwd
    setHighEventLED();
  } else if (swBackPushed(sys->sw_adc_raw)) {
    output->velocity[0] = -OUT_MOVE_VEL;
    output->velocity[1] = 0;
    output->omega = 0;
    omniMove(output, OUT_LIMIT_TEST);  // back
    setHighEventLED();
  } else if (swLeftPushed(sys->sw_adc_raw)) {
    output->velocity[0] = 0;
    output->velocity[1] = OUT_MOVE_VEL;
    output->omega = 0;
    omniMove(output, OUT_LIMIT_TEST);  // left
    setHighEventLED();
  } else if (swRightPushed(sys->sw_adc_raw)) {
    output->velocity[0] = 0;
    output->velocity[1] = -OUT_MOVE_VEL;
    output->omega = 0;
    omniMove(output, OUT_LIMIT_TEST);  // right
    setHighEventLED();
  } else if (swCentorPushed(sys->sw_adc_raw)) {
    output->velocity[0] = 0;
    output->velocity[1] = 0;
    output->omega = OUT_SPIN_OMG;
    omniMove(output, OUT_LIMIT_TEST);  // spin
    setHighEventLED();
  } else {
    output->velocity[0] = 0;
    output->velocity[1] = 0;
    output->omega = 0;
    omniStopAll(output);
    setLowEventLED();
  }
  actuator_motor_drv(0.0);
}

void dribblerTest(system_t * sys, output_t * output, can_raw_t * can_raw)
{
  if (swCentorPushed(sys->sw_adc_raw)) {
    if (can_raw->ball_detection[0]) {
      actuator_motor_drv(0.5);

    } else {
      actuator_motor_drv(0.20);
    }
    setHighEventLED();
  } else {
    actuator_motor_drv(0.0);
    setLowEventLED();
  }
  omniStopAll(output);
}

void kickerTest(system_t * sys, can_raw_t * can_raw, bool manual_mode, output_t * output)
{
  if (sys->kick_state != 0) {
    if (sys->kick_state > MAIN_LOOP_CYCLE / 2) {
      if (can_raw->ball_detection[0] == 0) {
        sys->kick_state = 0;
      }
    } else {
      sys->kick_state++;
    }
  }

  if (swCentorPushed(sys->sw_adc_raw)) {
    if (!manual_mode) {
      actuator_motor_drv(1.0);
    }
    setHighEventLED();
    if (can_raw->ball_detection[0] == 1 || manual_mode) {
      if (sys->kick_state == 0) {
        kicker_select_straight();
        kicker_kick_start(0.4);
        sys->kick_state = 1;
      }
    }
  } else if (swBackPushed(sys->sw_adc_raw)) {
    if (!manual_mode) {
      actuator_motor_drv(1.0);
    }
    setHighEventLED();
    if (can_raw->ball_detection[0] == 1 || manual_mode) {
      if (sys->kick_state == 0) {
        kicker_select_chip();
        kicker_kick_start(1.0);
        sys->kick_state = 1;
      }
    }
  } else {
    actuator_motor_drv(0.0);
    setLowEventLED();
    kicker_charge_start();
    actuator_kicker_cmd_voltage(350.0);
  }
  omniStopAll(output);
}

static float getTargetThetaInLatencyCheckMode(debug_t * debug, RobotCommandV2 * ai_cmd)
{
  if (!debug->latency_check.enabled) {
    return ai_cmd->target_global_theta;  // そもそも呼ばれないようにするべきだが、安全なのはこれ
  }

  if (debug->latency_check.seq_cnt > 0) {
    debug->latency_check.seq_cnt--;
  } else {
    // 終わった瞬間吹っ飛ぶので、指令値近くなったときに停止
    if (getAngleDiff(ai_cmd->target_global_theta, debug->latency_check.rotation_target_theta) < 0.1) {
      debug->latency_check.enabled = false;
    }
    // complete!!
  }
  return debug->latency_check.rotation_target_theta + (float)1 / MAIN_LOOP_CYCLE;  // 1 rad/s
}

void latencyCheck(system_t * sys, debug_t * debug, RobotCommandV2 * ai_cmd, output_t * output, imu_t * imu)
{
  const float OMEGA_GAIN_KP = 160.0;
  const float OMEGA_GAIN_KD = 4000.0;
  const float OUTPUT_OMEGA_LIMIT = 10.0;  // ~ rad/s

  if (debug->latency_check.enabled) {
    debug->latency_check.rotation_target_theta = getTargetThetaInLatencyCheckMode(debug, ai_cmd);
    output->omega = (getAngleDiff(debug->latency_check.rotation_target_theta, imu->yaw_rad) * OMEGA_GAIN_KP) - (imu->yaw_rate_rad_s * (OMEGA_GAIN_KD / MAIN_LOOP_CYCLE));

    output->omega = clampSize(output->omega, OUTPUT_OMEGA_LIMIT);
    output->velocity[0] = 0;
    output->velocity[1] = 0;

    omniMove(output, 10);
    return;
  } else {
    omniStopAll(output);
  }

  if (!swCentorPushed(sys->sw_adc_raw)) {
    debug->latency_check.seq_cnt = 0;
    return;
  }

  debug->latency_check.seq_cnt++;
  if (debug->latency_check.seq_cnt > MAIN_LOOP_CYCLE) {
    debug->latency_check.enabled = true;
    debug->latency_check.seq_cnt = MAIN_LOOP_CYCLE * 10;
    debug->latency_check.rotation_target_theta = ai_cmd->target_global_theta;
  }
}

void motorCalibration(system_t * sys)
{
  static uint32_t calib_start_cnt = 0;
  if (swRightPushed(sys->sw_adc_raw)) {
    calib_start_cnt++;
    if (calib_start_cnt > 1000) {
      actuator_motor_calib(0);
    }
  } else if (swLeftPushed(sys->sw_adc_raw)) {
    calib_start_cnt++;
    if (calib_start_cnt > 1000) {
      actuator_motor_calib(1);
    }
  } else {
    calib_start_cnt = 0;
  }
  kicker_charge_stop();
}

void manualPowerReset(system_t * sys)
{
  static int sw_push_cnt = 0;
  if (swCentorPushed(sys->sw_adc_raw)) {
    sw_push_cnt++;
  } else {
    sw_push_cnt = 0;
  }
  if (sw_push_cnt > MAIN_LOOP_CYCLE / 2) {
    sw_push_cnt = 0;
    resetPowerBoard();
  }
}

bool motorHighTemp(can_raw_t * can_raw)
{
  for (int i = 0; i < 4; i++) {
    if (can_raw->temp_motor[i] > 60) {
      return true;
    }
  }
  return false;
}

void maintaskRun(
  system_t * sys, RobotCommandV2 * ai_cmd, imu_t * imu, accel_vector_t * acc_vel, integ_control_t * integ, target_t * target, omni_t * omni, mouse_t * mouse, debug_t * debug, output_t * output,
  can_raw_t * can_raw, motor_t * motor, camera_t * cam)

{
  // デバッガ接続用にエラー入れる
  if (swCentorPushed(sys->sw_adc_raw)) {
    sys->error_flag = true;
  }

  if (sys->stop_flag) {
    clearSpeedContrlValue(acc_vel, target, imu, omni, motor);
  }

  bool local_deccel_control_flag = false;
  if (sys->main_mode == MAIN_MODE_MANUAL_CONTROL) {
    local_deccel_control_flag = true;
  }

  setLocalTargetSpeed(ai_cmd, target, imu);

  if (local_deccel_control_flag && cam->is_detected) {  // MANUAL MODEで、カメラ見えているときだけ上書き
    // 320x240
    //target->yaw_rps = (float)(cam->pos_xy[0] - 160) / 10;
    target->local_vel[1] = (float)(cam->pos_xy[0] - 160) / 100;
  }

  setTargetAccel(ai_cmd, acc_vel);

  accelControl(acc_vel, target);
  if (!motorHighTemp(can_raw)) {
    accelBoost(acc_vel, target, local_deccel_control_flag);
  }

  speedControl(acc_vel, target, imu);

  thetaControl(ai_cmd, imu, target);

  setTargetOmniAngle(target);
  clearOmniRotationAngleErrorIfStopped(ai_cmd, imu, sys, target, motor);
  omniAngleControl(target, output, motor);

  // いまのところvision lostしたら止める
  if (sys->main_mode == MAIN_MODE_CMD_DEBUG_MODE) {
    omniStopAll(output);
    //デバッグ用に出力しないだけなのでクリアはしない
  } else if (sys->stop_flag || ai_cmd->stop_emergency || !ai_cmd->is_vision_available || ai_cmd->elapsed_time_ms_since_last_vision > VISION_AGE_LIMIT_MS) {
    omniStopAll(output);
  } else {
    omniMoveIndiv(output, OMNI_OUTPUT_VOLTAGE_LIMIT);
  }

  captureDriveLog(debug, sys, ai_cmd, imu, acc_vel, target, output, motor, can_raw);

  sendActuatorCanCmdRun(ai_cmd, sys, can_raw);
}

void maintaskStop(output_t * output)
{
  omniStopAll(output);
  sendActuatorCanCmdStop();
}
