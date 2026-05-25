#include "DM_Motor_Test.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/HardwareRegistry.hpp"
#include "hardware_pool.hpp"
#include "../Drivers/DT7_Remote.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#undef LOG_TAG
#define LOG_TAG "DM_IntTest"
#include "../Core/EasyLog.hpp"

}

namespace ER {
namespace Tests {

class DM_Motor_Integration_Test {
public:
    static DM_Motor_Integration_Test& instance() {
        static DM_Motor_Integration_Test inst;
        return inst;
    }
    
    void init() {
        auto* can2 = HardwarePool::get_can_bus("CAN_2");
        if (!can2) {
            return;
        }
        
        pitch_motor_ = new Modules::DM_Motor_Test(
            "DM_Pitch2",
            can2,
            0x02,
            0x01,
            1000
        );
        
        yaw_motor_ = new Modules::DM_Motor_Test(
            "DM_Yaw",
            can2,
            0x06,
            0x05,
            1000
        );
        
        pitch1_motor_ = new Modules::DM_Motor_Test(
            "DM_Pitch1",
            can2,
            0x04,
            0x03,
            1000
        );
        
        pitch_motor_->on_init();
        yaw_motor_->on_init();
        
        if (pitch1_motor_->on_init()) {
            pitch1_motor_->setAnglePID(5.0f, 0.1f, 0.5f, 7.0f, 1.0f);
            pitch1_motor_->setAngleTarget(1.275f);
        }
        
        test_task_handle_ = xTaskCreateStatic(
            test_task_wrapper,
            "DM_Test",
            512,
            this,
            3,
            test_task_stack_,
            &test_task_buffer_
        );
    }
    
private:
    DM_Motor_Integration_Test() 
        : pitch_motor_(nullptr)
        , yaw_motor_(nullptr)
        , pitch1_motor_(nullptr)
        , test_task_handle_(nullptr)
        , send_count_(0)
        , pitch_step_(0)
        , yaw_step_(0)
        , pitch1_step_(0)
    {}
    
    static void test_task_wrapper(void* arg) {
        static_cast<DM_Motor_Integration_Test*>(arg)->test_task();
    }
    
    void test_task() {
        TickType_t last_wake = xTaskGetTickCount();
        const TickType_t period = pdMS_TO_TICKS(1);
        
        while (true) {
            vTaskDelayUntil(&last_wake, period);
            
            send_count_++;
            
            switch (send_count_ % 3) {
                case 0:
                    handleMotorStateMachine(pitch_motor_, pitch_step_, "Pitch2", false);
                    break;
                case 1:
                    handleMotorStateMachine(yaw_motor_, yaw_step_, "Yaw", false);
                    break;
                case 2:
                    handleMotorStateMachine(pitch1_motor_, pitch1_step_, "Pitch1", true);
                    break;
            }
            
            if (send_count_ % 1000 == 0) {
                LOG_I("[DM_TEST] Send count: %u", send_count_);
            }
        }
    }
    
    void handleMotorStateMachine(Modules::DM_Motor_Test* motor, uint8_t& step, const char* name, bool use_pid) {
        if (!motor) return;
        
        const auto& fb = motor->getFeedback();
        
        if (step == 0) {
            motor->clearError();
            step = 1;
        }
        else if (step == 1) {
            if (fb.error_code == 0) {
                motor->enable();
                step = 2;
            } else {
                motor->clearError();
            }
        }
        else if (step == 2) {
            if (fb.error_code == 1) {
                motor->setIsEnabled(true);
                step = 3;
            } else if (fb.error_code > 1) {
                motor->setIsEnabled(false);
                step = 0;
            }
        }
        else if (step == 3) {
            if (fb.error_code != 1) {
                motor->setIsEnabled(false);
                step = 0;
            } else if (use_pid) {
                motor->controlAngle(0.001f);
                return;
            }
        }
        
        motor->sendZeroControl();
    }
    
    Modules::DM_Motor_Test* pitch_motor_;
    Modules::DM_Motor_Test* yaw_motor_;
    Modules::DM_Motor_Test* pitch1_motor_;
    TaskHandle_t test_task_handle_;
    uint32_t send_count_;
    uint8_t pitch_step_;
    uint8_t yaw_step_;
    uint8_t pitch1_step_;
    
    StackType_t test_task_stack_[512];
    StaticTask_t test_task_buffer_;
};

}
}
