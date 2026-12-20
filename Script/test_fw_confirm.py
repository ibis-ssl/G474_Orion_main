# Linux/WSLでMainのFWVR処理にFlash、CAN、UARTの模擬入出力を与え、確定条件を調べる。
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STUBS = r"""
#include <assert.h>
#include <sys/mman.h>
#include <string.h>
#include <stddef.h>
#include "boot_image.h"
#include "fw_version.h"
#define FDCAN1 1
#define FDCAN2 2
#define HAL_OK 0
#define HAL_UART_STATE_READY 0
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define can1_send(id, buf) ((void)(buf))
#define can2_send(id, buf) ((void)(buf))
typedef struct { int Instance; } FDCAN_HandleTypeDef;
static struct { uint32_t VTOR; } registers;
#define SCB (&registers)
static struct { int gState; } huart2;
static bool fw_gateway_active;
static uint32_t now_ms;
static uint32_t HAL_GetTick(void) { return now_ms; }
static bool tx_failed;
static uint8_t sent[60];
static int HAL_UART_Transmit(void *port, uint8_t *buf, int size, int timeout)
{
  assert(port == &huart2 && size == 60 && timeout == 20);
  memcpy(sent, buf, size);
  return tx_failed;
}
"""

CASES = r"""
static void collect(unsigned mask)
{
  fw_version_start();
  assert(!fw_confirm_allowed);
  FDCAN_HandleTypeDef bus1 = {1}, bus2 = {2};
  uint8_t data[8] = {1};
  assert(!fw_version_can_rx(&bus1, 0x671, data));
  if (mask & 1) fw_version_can_rx(&bus1, 0x664, data);
  if (mask & 2) fw_version_can_rx(&bus1, 0x670, data);
  if (mask & 4) fw_version_can_rx(&bus2, 0x671, data);
  data[0] = (mask & 8) != 0;
  fw_version_can_rx(&bus2, 0x6c4, data);
  now_ms += 250;
  fw_version_process();
  fw_version_response_t reply;
  memcpy(&reply, sent, sizeof(reply));
  assert(reply.crc32c == fw_version_crc32c(sent, 56));
  assert(reply.present_mask & FW_PRESENT_EXTENDED);
  assert(!!(reply.valid_mask & FW_VALID_PERIPHERALS) == (mask == 15));
}

int main(void)
{
  void *base = (void *)BOOTLOADER_FLASH_BASE;
  assert(mmap(base, 0x80000, PROT_READ|PROT_WRITE,
              MAP_ANONYMOUS|MAP_PRIVATE|MAP_FIXED_NOREPLACE, -1, 0) == base);
  SCB->VTOR = BOOT_SLOT_B_BASE;
  fw_version_t *v = (void *)(BOOT_SLOT_B_BASE + 0x400);
  *v = (fw_version_t){FW_VERSION_MAGIC, 5};
  boot_image_metadata_t *m = (void *)BOOT_METADATA_SLOT_B_BASE;
  *m = (boot_image_metadata_t){BOOT_IMAGE_METADATA_MAGIC, 1, sizeof(*m), 1,
      BOOT_IMAGE_STATE_PENDING, 1, BOOT_SLOT_B_BASE, 4096, 0x12345678, 0};
  collect(15);
  assert(!fw_confirm_allowed);  // metadata CRC mismatch
  m->record_crc32c = fw_version_crc32c(m, 32);
  for (int mask = 0; mask < 15; ++mask) {
    collect(mask);
    assert(!fw_confirm_allowed);
  }
  tx_failed = true;
  collect(15);
  assert(!fw_confirm_allowed);
  tx_failed = false;
  now_ms = UINT32_MAX - 500;
  collect(15);
  assert(fw_confirm_allowed && sent[5] == 1 && sent[6] == 0xfe && sent[7] == 0xbc);
  assert(fw_version_response.entry[1].image_crc32c == 0x12345678);
  now_ms += 1999;
  fw_version_process();
  assert(fw_confirm_allowed);
  now_ms++;
  fw_version_process();
  assert(!fw_confirm_allowed);
  collect(15);
  assert(fw_confirm_allowed);
  m->state = BOOT_IMAGE_STATE_CONFIRMED;
  m->record_crc32c = fw_version_crc32c(m, 32);
  collect(15);
  assert(!fw_confirm_allowed && sent[6] == 0xbe && sent[7] == 0xfe);
}
"""


def main():
    code = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
    start = code.index("typedef struct __attribute__((packed)) {\n  uint32_t build_id;")
    end = code.index("static void fw_gateway_send_uart_reply(void)", start)
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "fw_confirm"
        subprocess.run(
            ["gcc", "-std=gnu11", "-Wall", "-Werror", "-Wno-int-to-pointer-cast",
             "-ICore/Inc", "-IBootloader/Inc", "-x", "c", "-", "-o", exe],
            input=STUBS + code[start:end] + CASES, text=True, cwd=ROOT, check=True)
        subprocess.run([exe], check=True)
    print("FWVR confirmation checks passed")


if __name__ == "__main__":
    main()
