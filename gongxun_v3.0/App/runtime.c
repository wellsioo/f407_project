#include "runtime.h"
#include "FreeRTOS.h"
#include "task.h"
#include "board.h"
#include "stm32f407xx.h"
#include "bench.h"
#include "console.h"
#include "queue.h"
#include "motor_bus.h"
#include "attitude.h"
#include "dispatch.h"
#include "race_app.h"

static StaticTask_t bus_tcb, control_tcb, sensor_tcb, mission_tcb;
static StaticTask_t idle_tcb, debug_tcb, safety_tcb;
static StackType_t bus_stack[1024], control_stack[768], sensor_stack[512], mission_stack[1536];
static StackType_t idle_stack[configMINIMAL_STACK_SIZE], debug_stack[1024], safety_stack[256];
static TaskHandle_t bus_task, control_task, sensor_task, mission_task, debug_task, safety_task;
static volatile uint32_t bus_ms, debug_ms, sensor_ms, mission_ms, health_count;
static volatile uint32_t max_debug_gap, max_bus_gap, debug_stalls;
static volatile uint32_t control_since;
static volatile bool control_busy;

/* The bus hands one immutable snapshot to the controller at a time. */
typedef struct {
    DriveCycle cycle;
    uint32_t ticket;
} ControlWork;
static QueueHandle_t control_queue, codes, reviews;
static StaticQueue_t control_storage, code_storage, review_storage;
static uint8_t control_data[sizeof(ControlWork)];
#define REVIEW_COUNT 12U
static uint8_t code_data[REVIEW_COUNT * sizeof(MissionInput)];
static uint8_t review_data[REVIEW_COUNT * sizeof(Mission)];
static DriveOutput completed;
#define CONTROL_WAIT_TICKS pdMS_TO_TICKS(3U)

static const char *volatile fault_file;
static volatile uint32_t fault_line;

void Kernel_Fatal(const char *file, uint32_t line)
{
    taskDISABLE_INTERRUPTS();
    fault_file = file; /* inspect these two variables over SWD */
    fault_line = line;
    Board_EmergencyStop();
    for (;;) {}
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    Kernel_Fatal(name, 0);
}

void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack,
                                   uint32_t *words)
{
    *tcb = &idle_tcb;
    *stack = idle_stack;
    *words = configMINIMAL_STACK_SIZE;
}

static void run_debug(void *arg)
{
    (void)arg;
    if (!Serial_Open(PORT_DEBUG, DEBUG_BAUD)) Kernel_Fatal(__FILE__, __LINE__);
    Bench_Init();
    for (;;) {
        uint32_t now = Board_Millis();
        uint32_t gap = now - debug_ms;
        if (gap > max_debug_gap) max_debug_gap = gap;
        debug_ms = now;
        Bench_Poll();
        vTaskDelay(1);
    }
}

void Runtime_Lock(void) { taskENTER_CRITICAL(); }
void Runtime_Unlock(void) { taskEXIT_CRITICAL(); }

static void run_bus(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t now = Board_Millis();
        uint32_t gap = now - bus_ms;
        if (gap > max_bus_gap) max_bus_gap = gap;
        bus_ms = now;
        MotorBus_Poll(now);
        vTaskDelay(1);
    }
}

/* Bus task only. Late completions must never trigger the next movement. */
bool Dispatch_Control(const DriveCycle *cycle, DriveOutput *output)
{
    static uint32_t ticket;
    ControlWork work;
    uint32_t reply;
    TickType_t start = xTaskGetTickCount();
    TickType_t elapsed = 0;
    work.cycle = *cycle;
    work.ticket = ++ticket;
    control_since = Board_Millis();
    control_busy = true;
    if (xQueueSend(control_queue, &work, 0) != pdPASS) {
        control_busy = false;
        return false;
    }
    do {
        if (!xTaskNotifyWait(0U, UINT32_MAX, &reply, CONTROL_WAIT_TICKS - elapsed))
            return false;
        elapsed = xTaskGetTickCount() - start;
        if (reply == work.ticket && elapsed <= CONTROL_WAIT_TICKS) {
            /* Only this task can submit another cycle. */
            control_busy = false;
            *output = completed;
            return true;
        }
    } while (elapsed < CONTROL_WAIT_TICKS);
    return false;
}

static void run_control(void *arg)
{
    ControlWork work;
    (void)arg;
    for (;;) {
        if (xQueueReceive(control_queue, &work, portMAX_DELAY) == pdPASS) {
            Drive_Update(&work.cycle, &completed);
            control_busy = false;
            xTaskNotify(bus_task, work.ticket, eSetValueWithOverwrite);
        }
    }
}

static void run_sensor(void *arg)
{
    (void)arg;
    for (;;) {
        sensor_ms = Board_Millis();
        Attitude_Poll(sensor_ms);
        vTaskDelay(1);
    }
}

bool Dispatch_SubmitCode(const MissionInput *input)
{
    return xQueueSend(codes, input, 0) == pdPASS;
}

bool Dispatch_TakeReview(Mission *review)
{
    return xQueueReceive(reviews, review, 0) == pdPASS;
}

static void run_mission(void *arg)
{
    Mission mission;
    MissionInput input;
    (void)arg;
    Mission_Reset(&mission);
    for (;;) {
        mission_ms = Board_Millis();
        RaceApp_Poll(mission_ms);
        /* 台架任务码独立校验，不能覆盖已锁定的实车任务。 */
        if (xQueueReceive(codes, &input, 0) == pdPASS) {
            if (!Mission_Receive(&mission, &input)) Kernel_Fatal(__FILE__, __LINE__);
            Mission_Step(&mission);
            (void)xQueueSend(reviews, &mission, 0);
            Mission_Reset(&mission);
        }
        vTaskDelay(1);
    }
}

static void run_safety(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    (void)arg;
    Board_WatchdogStart();
    for (;;) {
        uint32_t now = Board_Millis();
        uint32_t bus_gap = now - bus_ms;
        bool ctrl_stalled = control_busy && (now - control_since > 30U);
        if (now - debug_ms > 100U) {
            /* 低优先级调试任务短暂被高优先级抢占只记数，不误杀正在进行的比赛。 */
            ++debug_stalls;
        }
        if (now - sensor_ms > 100U || bus_gap > 30U || now - mission_ms > 100U || ctrl_stalled) {
            (void)RaceApp_Abort();
            MotorBus_Abort();
            if (bus_gap > 100U) {
                /* 总线任务已无法继续执行，直接寄存器级急停兜底。 */
                /* 直接急停后绝不恢复旧 TX 队列。复位不会自动认标发车。 */
                __disable_irq();
                Board_EmergencyStop();
                NVIC_SystemReset();
            }
        } else {
            Board_WatchdogFeed();
        }
        ++health_count;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

/* Keep the original fields in their original order for terminal clients. */
void Runtime_Report(void)
{
    Console_Print("RTOS %s tick=%lu health=%lu bench_max_ms=%lu motion_max_ms=%lu "
                  "stack_words=%lu/%lu/%lu control_sensor_mission=%lu/%lu/%lu\r\n",
                  tskKERNEL_VERSION_NUMBER, (unsigned long)xTaskGetTickCount(),
                  (unsigned long)health_count, (unsigned long)max_debug_gap,
                  (unsigned long)max_bus_gap,
                  (unsigned long)uxTaskGetStackHighWaterMark(debug_task),
                  (unsigned long)uxTaskGetStackHighWaterMark(bus_task),
                  (unsigned long)uxTaskGetStackHighWaterMark(safety_task),
                  (unsigned long)uxTaskGetStackHighWaterMark(control_task),
                  (unsigned long)uxTaskGetStackHighWaterMark(sensor_task),
                  (unsigned long)uxTaskGetStackHighWaterMark(mission_task));
}

#define CREATE(fn, name, stack, pri, tcb) xTaskCreateStatic( \
    fn, name, sizeof(stack)/sizeof((stack)[0]), NULL, pri, stack, &tcb)

void Runtime_Start(void)
{
    control_queue = xQueueCreateStatic(1U, sizeof(ControlWork), control_data, &control_storage);
    codes = xQueueCreateStatic(REVIEW_COUNT, sizeof(MissionInput), code_data, &code_storage);
    reviews = xQueueCreateStatic(REVIEW_COUNT, sizeof(Mission), review_data, &review_storage);
    configASSERT(control_queue && codes && reviews);
    bus_ms = debug_ms = sensor_ms = mission_ms = Board_Millis();
    safety_task = CREATE(run_safety, "safety", safety_stack, 6, safety_tcb);
    bus_task = CREATE(run_bus, "motor_bus", bus_stack, 5, bus_tcb);
    control_task = CREATE(run_control, "control", control_stack, 4, control_tcb);
    sensor_task = CREATE(run_sensor, "sensor", sensor_stack, 3, sensor_tcb);
    mission_task = CREATE(run_mission, "mission", mission_stack, 2, mission_tcb);
    debug_task = CREATE(run_debug, "debug", debug_stack, 1, debug_tcb);
    configASSERT(safety_task && bus_task && control_task && sensor_task && mission_task && debug_task);
    vTaskStartScheduler();
    Kernel_Fatal(__FILE__, __LINE__);
}
