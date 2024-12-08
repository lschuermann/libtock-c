/* vim: set sw=2 expandtab tw=80: */

#include <libtock/tock.h>

static void upcall(__attribute__ ((unused)) int arg0,
                          __attribute__ ((unused)) int arg1,
                          __attribute__ ((unused)) int arg2,
                          __attribute__ ((unused)) void* ud) {
  command(0x99999999, 2, 0, 0);
}

int main(void) {
    subscribe(0x99999999, 0, upcall, NULL);
    command(0x99999999, 1, 0, 0);
    for (;;) {
	yield();
    }
    return 0;
}
