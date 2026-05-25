#include "CPUMonitor.hpp"

extern "C" {

void cpu_monitor_on_idle(void) {
    ER::CPUMonitor::instance().on_idle_tick();
}

}
