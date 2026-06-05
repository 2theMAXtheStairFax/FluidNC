// machine_init.cpp — FluidNC custom machine initialization hook
//
// FluidNC calls machine_init() after the motion system is ready.
// Drop this file alongside pi_uart_task.cpp in:
//   FluidNC/FluidNC/src/Custom/

extern void register_pi_uart_task();

void machine_init() {
    register_pi_uart_task();
}
