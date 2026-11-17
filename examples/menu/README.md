Menu
====

The trusted menu process for boards that share their screen through the
kernel's focus manager (`capsules_extra::focus`), such as the
`esp32-c3-devkit-rust-2`. The kernel recognizes it by its process name, `menu`.

- Lists the other processes. Selecting one gives it the screen, and starts it
  if it is stopped, or boots it again if it exited.
- Holding the down and side buttons for 2 seconds returns to the menu from any
  process. The menu also takes the screen back when the focused process stops
  or faults, and gets it back when the process returns it.
- Settings: screen brightness, and blanking the screen after a period without
  button presses. Any button wakes the screen up again.
- Settings, "Clear storage" (after a confirmation prompt): erases the kernel's
  key-value store, i.e. the stored data of every process. The menu terminates
  the other processes first, so that they cannot write data they hold in
  memory back, and boots those that were running again afterwards. Only shown
  if the kernel has the KV wipe driver (driver number `0xC0002`), which only
  the menu may use.
- Draws a status bar (process name and battery level), which is shown over
  the top 8 rows of the focused process if it asks for it.

Buttons: 0 left, 1 up, 2 down, 3 right, 4 side. Up/down move, right or side
select, left goes back.

The battery level is read from the MAX17043 fuel gauge driver, if the board
has one. The focus manager's control driver and the fuel gauge driver have no
standardized interfaces; their driver numbers are those of the
`esp32-c3-devkit-rust-2` board.
