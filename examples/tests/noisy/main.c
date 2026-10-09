// Stress app: RNG reads and a console line every 20 ms.
#include <stdint.h>
#include <stdio.h>

#include <libtock-sync/peripherals/rng.h>
#include <libtock-sync/services/alarm.h>

static uint8_t buf[32];

int main(void) {
  uint32_t i = 0;
  while (1) {
    int count = 0;
    libtocksync_rng_get_random_bytes(buf, sizeof(buf), sizeof(buf), &count);
    printf("[noisy] %6lu %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x"
           "%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
           (unsigned long)i++, buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
           buf[8], buf[9], buf[10], buf[11], buf[12], buf[13], buf[14], buf[15], buf[16], buf[17],
           buf[18], buf[19], buf[20], buf[21], buf[22], buf[23], buf[24], buf[25], buf[26],
           buf[27], buf[28], buf[29], buf[30], buf[31]);
    libtocksync_alarm_delay_ms(20);
  }
}
