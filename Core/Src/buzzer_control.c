// 電圧・異常・通信状態の優先順位に従って警告音を制御する。
#include "buzzer_control.h"

#include "actuator.h"
#include "can_ibis.h"
#include "management.h"
#include "robot_packet.h"
#include "stdbool.h"
#include "stdint.h"
#include <math.h>

float getBatteryRemain(can_raw_t * can_raw)
{
  static float voltage;
  const float sample = can_raw->power_voltage[0];
  if (!(sample > 0.0f && isfinite(sample))) {
    voltage = 0.0f;
  } else if (voltage == 0.0f || fabsf(sample - voltage) < 0.0001f) {
    voltage = sample;
  } else {
    voltage += 0.01f * (sample - voltage);
  }
  return voltage;
}

bool isLowVoltage(can_raw_t * can_raw)
{
  const float voltage = getBatteryRemain(can_raw);
  return voltage > 0 && voltage < LOW_VOLTAGE_LIMIT;
}

bool isVisionLost(system_t * sys, connection_t * con, RobotCommandV2 * ai_cmd)
{
  static bool is_vision_available_once = false;
  if (!con->connected_ai) {
    return false;
  }

  /*if (ai_cmd->is_vision_available) {
    is_vision_available_once = true;
    return false;
  }*/

  if (ai_cmd->elapsed_time_ms_since_last_vision < 500) {
    is_vision_available_once = true;
    return false;
  }

  if (sys->main_mode > MAIN_MODE_CMD_DEBUG_MODE) {
    return false;
  }

  if (is_vision_available_once == false) {
    return false;
  }

  return true;
}

void buzzerControl(can_raw_t * can_raw, system_t * sys, connection_t * con, RobotCommandV2 * ai_cmd)
{
  static bool buzzer_state = false;
  static uint32_t buzzer_cnt = 0;
  static float buzzer_frq_offset__gain = 1.0;
  enum warning { NONE, LOW, CRITICAL, ERROR_TONE };
  static enum warning previous;
  static uint32_t since;
  const float voltage = getBatteryRemain(can_raw);
  enum warning next = NONE;
  if (sys->error_flag) {
    next = ERROR_TONE;
  } else if (voltage > 0 && voltage < LOW_VOLTAGE_LIMIT) {
    next = voltage <= 21.0f ? CRITICAL : LOW;
  }
  if (previous != next) {
    previous = next;
    since = sys->system_time_ms;
    buzzer_cnt = 0;
    buzzer_state = false;
    actuator_buzzer_off();
  }
  if (next != NONE) {
    uint32_t ms = sys->system_time_ms - since;
    bool fast = next == ERROR_TONE;
    if (next == CRITICAL) {
      fast = ms % 2000U >= 1000U;
      ms %= 1000U;
    }
    const bool on = fast ? ms % 84U < 42U : ms % 404U < 202U;
    if (on != buzzer_state || (next == CRITICAL && ms == 0)) {
      buzzer_state = on;
      if (on) {
        actuator_buzzer_frq_on(fast ? 2200 : 2000);
      } else {
        actuator_buzzer_off();
      }
    }
    return;
  }
  buzzer_cnt++;
  if (canRxTimeoutDetection(can_raw) && sys->main_mode <= MAIN_MODE_CMD_DEBUG_MODE) {  // 内部通信切断時
    if (buzzer_cnt > 200) {
      buzzer_cnt = 0;
      if (buzzer_state == false) {
        buzzer_state = true;
        actuator_buzzer_frq_on(500 * buzzer_frq_offset__gain);
        buzzer_frq_offset__gain *= 1.122462;
        if (buzzer_frq_offset__gain > 1.2) {
          buzzer_frq_offset__gain = 1.0;
        }
      } else {
        buzzer_state = false;
        actuator_buzzer_off();
      }
    }
  } else if (isVisionLost(sys, con, ai_cmd)) {
    if (buzzer_cnt > 20) {
      buzzer_cnt = 0;
      if (buzzer_state == false) {
        buzzer_state = true;
        actuator_buzzer_frq_on(2000 * buzzer_frq_offset__gain);
        buzzer_frq_offset__gain *= 1.122462;
        if (buzzer_frq_offset__gain > 1.2) {
          buzzer_frq_offset__gain = 1.0;
        }
      } else {
        buzzer_state = false;
        actuator_buzzer_off();
      }
    }
  } else if (buzzer_state) {
    buzzer_state = false;
    actuator_buzzer_off();
  }
}