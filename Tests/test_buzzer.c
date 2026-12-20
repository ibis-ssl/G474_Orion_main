// 500 Hzで本体のブザー制御を呼び、電圧境界と発音周期を照合する。
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef struct { float power_voltage[1]; } can_raw_t;
typedef struct { unsigned system_time_ms, main_mode, error_flag; } system_t;
typedef struct { bool connected_ai; } connection_t;
typedef struct { unsigned elapsed_time_ms_since_last_vision; } RobotCommandV2;
#define LOW_VOLTAGE_LIMIT 22.5f
#define MAIN_MODE_CMD_DEBUG_MODE 1
static unsigned tone;
static void actuator_buzzer_frq_on(float hz) { tone = hz; }
static void actuator_buzzer_off(void) { tone = 0; }
static bool canRxTimeoutDetection(can_raw_t *raw) { return false; }
#include "../Core/Src/buzzer_control.c"

int main(void) {
  can_raw_t raw = {0};
  system_t sys = {0};
  connection_t con = {0};
  RobotCommandV2 cmd = {0};
  const float volts[] = {0, 24, 22.5f, 22.499f, 21.001f, 21, 20.999f};
  for (unsigned i=0; i<sizeof(volts)/sizeof(*volts); ++i) {
    raw.power_voltage[0] = 0;
    buzzerControl(&raw, &sys, &con, &cmd);
    assert(!tone);
    raw.power_voltage[0] = volts[i];
    for (unsigned ms=0; ms<=2040; ms+=2, sys.system_time_ms+=2) {
      buzzerControl(&raw, &sys, &con, &cmd);
      unsigned t = volts[i]<=21 ? ms%1000 : ms;
      bool fast = volts[i]<=21 && ms/1000%2;
      unsigned hz = fast ? (t/42%2 ? 0 : 2200) : (t/202%2 ? 0 : 2000);
      assert(tone == (volts[i]>0 && volts[i]<22.5f ? hz : 0));
    }
  }
  sys.error_flag = 1;
  buzzerControl(&raw, &sys, &con, &cmd);
  assert(tone==2200);
}
