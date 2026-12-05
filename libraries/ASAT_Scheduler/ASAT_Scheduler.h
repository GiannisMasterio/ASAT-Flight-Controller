#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_HAL/Semaphores.h>
#include <AP_HAL/Util.h>
#include <AP_Math/AP_Math.h>
#include "PerfomanceInfo.h"       // loop perf monitoring

// TA PROCESSES PREPEI  NA XWRISTOUNE SE FAST KAI SLOW

struct Task {

  void (*function)();  // deikths gia th synarthsh poy tha treksei
  uint_32_t interval_us; // kathe pote na trexei 
  uint32_t max_time_us; // max execution time - estimated
  uint32_t last_run_us;

}

class ASAT_Scheduler
{

private:
    Task* tasks;
    uint8_t num_tasks;
    uint32_t loop_period_us;
    uint32_t log_performance_bit;
public:
    // arxikopoiw ton scheduler
    ASAT_Scheduler(Task* task_list, uint8_t count, uint32_t period_us) : tasks(task_list), num_tasks(count), loop_period_us(period_us){}
    
    void run(uint32_t time_available_us, uint32_t (*micros_fn)() ) {
        // synolika exw available enan xrono me bash th base freq olwn twn leitoyrgiwn
        // 
        uint32_t now = micros_fn();
        for(int uint8_t i=0; i<num_tasks; i++){
           uint32_t dt = now - tasks[i].last_run_us;
           if(dt>=tasks[i].last_run_us &&  tasks[i].max_time_us <= time_available_us){
                uint32_t start_time = micros_fn();

                tasks[i].function();
                uint32_t elapsed = micros_fn() - start;

                tasks[i].last_run_us = start;

                if (elapsed >= time_available_us) {
                    break; // Τέλος διαθέσιμου χρόνου για αυτό το tick
                }
                time_available_us -= elapsed;
                now = micros_fn();
            }
        } 
    }


    // called by vehicle's main loop - which should be the only thing
    // that function does
    void loop();
    // call to update any logging the scheduler might do
    void update_logging();
    // write out PERF message to logger
    void Log_Write_Performance();



};
