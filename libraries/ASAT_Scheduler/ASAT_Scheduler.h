#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_HAL/Semaphores.h>
#include <AP_HAL/Util.h>
#include <AP_Math/AP_Math.h>
#include "PerfomanceInfo.h"       // loop perf monitoring

// TA PROCESSES PREPEI  NA XWRISTOUNE SE FAST KAI SLOW

struct Task {

  void (*function)();  // deikths gia th synarthsh poy tha treksei
  uint32_t interval_us; // kathe pote na trexei 
  uint32_t max_time_us; // max execution time - estimated
  uint32_t last_run_us;

};

class ASAT_Scheduler
{

private:
    Task* tasks;
    uint8_t num_tasks;
    uint32_t loop_period_us;
    uint32_t log_performance_bit;

    static ASAT_Scheduler* _singleton;

    ASAT_Scheduler(Task* task_list, uint8_t count, uint32_t period_us) : tasks(task_list), num_tasks(count), loop_period_us(period_us) {}
public:
    // arxikopoiw ton scheduler
    static ASAT_Scheduler& get_singleton( Task* task_list, uint8_t count, uint32_t period_us);    
    // everyone will receive the same singleton and will not be able to modify it

    void init(uint32_t time_available_us, uint32_t (*micros_fn)());
    void loop(const AP_Scheduler::Task *tasks, uint8_t num_tasks, uint32_t log_performance_bit);

    // call to update any logging the scheduler might do
    void update_logging();

    // write out PERF message to logger
    void log_write_performance();
    void tick();

    uint16_t get_loop_rate_hz() const ;

};
