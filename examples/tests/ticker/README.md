Alarm ticker
============

Runs a 1 ms alarm loop and prints, once a second, the number of wakeups and
the worst gap between two of them: a userspace view of timer and interrupt
latency. Useful next to other apps (e.g. `whileone`, `noisy`) to see how the
kernel shares the CPU.
