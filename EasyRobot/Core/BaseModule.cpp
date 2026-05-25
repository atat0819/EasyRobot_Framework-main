#include "BaseModule.hpp"
#include "Scheduler.hpp"

namespace ER {

BaseModule::BaseModule(const char* name, Frequency freq) {
    static std::atomic<ModuleId> next_id{1};
    info_.name = name;
    info_.id = next_id.fetch_add(1, std::memory_order_relaxed);
    info_.frequency = freq;
    this->name = name;
}

void BaseModule::on_error(uint32_t error_code) {
    set_error(error_code);
}

void BaseModule::report_error(uint32_t error_code, const char* message) {
    ErrorInfo error;
    error.source_module = info_.id;
    error.error_code = error_code;
    error.message = message;
    error.timestamp = Scheduler::get_instance().get_tick();
    
    Scheduler::get_instance().report_error(error);
}

}
