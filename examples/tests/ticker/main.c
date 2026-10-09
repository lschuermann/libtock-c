// Stress app: a 1 ms alarm loop; prints the worst gap between wakeups once a
// second, as a userspace view of timer/interrupt latency.
#include <stdint.h>
#include <stdio.h>

#include <libtock-sync/services/alarm.h>
#include <libtock/peripherals/syscalls/alarm_syscalls.h>

int main(void) {
  uint32_t freq;
  libtock_alarm_command_get_frequency(&freq);
  uint32_t last, start;
  libtock_alarm_command_read(&last);
  start = last;
  uint32_t n = 0, max_gap = 0, total = 0;
  while (1) {
    libtocksync_alarm_delay_ms(1);
    uint32_t now;
    libtock_alarm_command_read(&now);
    uint32_t gap = now - last;
    last = now;
    if (gap > max_gap) max_gap = gap;
    n++;
    if (now - start >= freq) {
      total += n;
      printf("[ticker] %lu wakeups/s, max gap %lu us, total %lu\n", (unsigned long)n,
             (unsigned long)((uint64_t)max_gap * 1000000 / freq), (unsigned long)total);
      n = 0;
      max_gap = 0;
      start = now;
    }
  }
}
