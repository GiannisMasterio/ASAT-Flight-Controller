#include "ASAT_Scheduler.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_Common/ExpandingString.h>
#include <AP_HAL/SIMState.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

#include <stdio.h>

#define SCHEDULER_DEFAULT_LOOP_RATE 400

#define debug(level, fmt, args...)   do { if ((level) <= _debug.get()) { hal.console->printf(fmt, ##args); }} while (0)

extern const AP_HAL::HAL& hal;

// Τα ticks είναι τα χρονικά βήματα (time steps) που χρησιμοποιεί ένας Scheduler για να μετράει τον χρόνο και να προγραμματίζει πότε θα εκτελεστεί μια εργασία.
// Τα Singletons (Μοναδικά αντικείμενα) είναι ένα design pattern στον προγραμματισμό που εξασφαλίζει ότι από μια συγκεκριμένη κλάση θα υπάρχει μόνο ένα αντικείμενο (instance) σε ολόκληρο το πρόγραμμα.

/*
 * Get the ASAT_Scheduler singleton
 */

ASAT_Scheduler& ASAT_Scheduler::get_singleton(Task* task_list,uint8_t count,uint32_t period_us)

{
    static ASAT_Scheduler instance(task_list,count,period_us); // local static object
    return instance;
}

// initialise the scheduler
void ASAT_Scheduler::init(const AP_Scheduler::Task *tasks, uint8_t num_tasks, uint32_t log_performance_bit)
{
    // sanity check the task lists to ensure the priorities are
    uint8_t old = 0;
    for (uint8_t i=0; i<_num_common_tasks; i++) {
        if (_common_tasks[i].priority < old){
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            break;
        }
        old = _common_tasks[i].priority;
    }
    old = 0;
    for (uint8_t i=0; i<_num_vehicle_tasks; i++) {
        if (_vehicle_tasks[i].priority < old) {
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            break;
        }
        old = _vehicle_tasks[i].priority;
    }
}

void ASAT_Scheduler::loop(uint32_t time_available_us, uint32_t (*micros_fn)()) {
        // synolika exw available enan xrono me bash th base freq olwn twn leitoyrgiwn
        uint32_t now = micros_fn();
        for (uint8_t i=0; i<num_tasks; i++){
           uint32_t dt = now - tasks[i].last_run_us;
           if(dt>=tasks[i].interval_us &&  tasks[i].max_time_us <= time_available_us){
                uint32_t start_time = micros_fn();

                tasks[i].function(); // kanw to task
                uint32_t elapsed = micros_fn() - start_time; // tosos xronos perase

                tasks[i].last_run_us = micros_fn();

                if (elapsed >= time_available_us) {
                    break; // Τέλος διαθέσιμου χρόνου για αυτό το tick
                }
                time_available_us -= elapsed;
                now = micros_fn();
            }
        } 
    }


uint16_t ASAT_Scheduler::get_loop_rate_hz() const {
        return (loop_period_us > 0) ? (1000000UL / loop_period_us) : 400;
}

// one tick has passed
void ASAT_Scheduler::tick(void)
{
    _tick_counter++;
    _tick_counter32++;
}

/*
  run one tick
  this will run as many scheduler tasks as we can in the specified time
 */

void ASAT_Scheduler::update_logging()
{ /*
    if (debug_flags()) {
        perf_info.update_logging();
    }
    if (_log_performance_bit != (uint32_t)-1 &&
        AP::logger().should_log(_log_performance_bit)) {
        Log_Write_Performance();
    }
    perf_info.set_loop_rate(get_loop_rate_hz());
    perf_info.reset();
    // dynamically update the per-task perf counter
    if (!(_options & uint8_t(Options::RECORD_TASK_INFO)) && perf_info.has_task_info()) {
        perf_info.free_task_info();
    } else if ((_options & uint8_t(Options::RECORD_TASK_INFO)) && !perf_info.has_task_info()) {
        perf_info.allocate_task_info(_num_tasks);
    } */
}