/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "ins_task.h"
#include "motor_task.h"
#include "referee_task.h"
#include "sp_vision.h"
#include "daemon.h"
#include "HT04.h"
#include "dmmotor.h"
#include "buzzer.h"

#include "bsp_log.h"

osThreadId insTaskHandle;
osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId daemonTaskHandle;
osThreadId uiTaskHandle;

#if defined(FRICTION_BOARD)
#define MOTOR_TASK_PERIOD_MS 1U
#else
#define MOTOR_TASK_PERIOD_MS 2U
#endif
#define ROBOT_TASK_PERIOD_MS 5U

void StartINSTASK(void const *argument);
void StartMOTORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartUITASK(void const *argument);

/**
 * @brief 初始化机器人任务,所有持续运行的任务都在这里初始化
 *
 */
void OSTaskInit()
{
#if !defined(FRICTION_BOARD)
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
    insTaskHandle = osThreadCreate(osThread(instask), NULL); // 由于是阻塞读取传感器,为姿态解算设置较高优先级,确保以1khz的频率执行
    // // 后续修改为读取传感器数据准备好的中断处理,
#endif

#if defined(FRICTION_BOARD)
    osThreadDef(motortask, StartMOTORTASK, osPriorityAboveNormal, 0, 256);
#else
    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
#endif
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

#if defined(FRICTION_BOARD)
    osThreadDef(daemontask, StartDAEMONTASK, osPriorityBelowNormal, 0, 128);
#else
    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
#endif
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

#if !defined(FRICTION_BOARD)
    osThreadDef(uitask, StartUITASK, osPriorityNormal, 0, 512);
    uiTaskHandle = osThreadCreate(osThread(uitask), NULL);
#endif

#if !defined(FRICTION_BOARD)
    DMMotorControlInit(); // 没有注册DM电机则不会执行
    HTMotorControlInit(); // 没有注册HT电机则不会执行
#endif
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    static float ins_start;
    static float ins_dt;
    INS_Init(); // 确保BMI088被正确初始化.
    LOGINFO("[freeRTOS] INS Task Start");
    for (;;)
    {
        // 1kHz
        ins_start = DWT_GetTimeline_ms();
        INS_Task();
        ins_dt = DWT_GetTimeline_ms() - ins_start;
        if (ins_dt > 1)
            LOGERROR("[freeRTOS] INS Task is being DELAY! dt = [%f]", &ins_dt);
        SP_VisionSend(); // 姿态解算完成后立即同步给自瞄
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
#if !defined(FRICTION_BOARD)
    static float motor_dt;
    static float motor_start;
#endif
    LOGINFO("[freeRTOS] MOTOR Task Start");
    for (;;)
    {
        // FRICTION_BOARD: 1kHz; other boards: 500Hz
#if !defined(FRICTION_BOARD)
        motor_start = DWT_GetTimeline_ms();
#endif
        MotorControlTask();
#if !defined(FRICTION_BOARD)
        motor_dt = DWT_GetTimeline_ms() - motor_start;
        if (motor_dt > MOTOR_TASK_PERIOD_MS)
            LOGERROR("[freeRTOS] MOTOR Task is being DELAY! dt = [%f]", &motor_dt);
#endif
        osDelay(MOTOR_TASK_PERIOD_MS);
    }
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
#if !defined(FRICTION_BOARD)
    static float daemon_dt;
    static float daemon_start;
    BuzzerInit();
#endif
    LOGINFO("[freeRTOS] Daemon Task Start");
    for (;;)
    {
        // 100Hz
#if !defined(FRICTION_BOARD)
        daemon_start = DWT_GetTimeline_ms();
#endif
        DaemonTask();
#if !defined(FRICTION_BOARD)
        BuzzerTask();
        daemon_dt = DWT_GetTimeline_ms() - daemon_start;
        if (daemon_dt > 10)
            LOGERROR("[freeRTOS] Daemon Task is being DELAY! dt = [%f]", &daemon_dt);
#endif
        osDelay(10);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
#if !defined(FRICTION_BOARD)
    static float robot_dt;
    static float robot_start;
#endif
    LOGINFO("[freeRTOS] ROBOT core Task Start");
    // 200Hz
    for (;;)
    {
#if !defined(FRICTION_BOARD)
        robot_start = DWT_GetTimeline_ms();
#endif
        RobotTask();
#if !defined(FRICTION_BOARD)
        robot_dt = DWT_GetTimeline_ms() - robot_start;
        if (robot_dt > ROBOT_TASK_PERIOD_MS)
            LOGERROR("[freeRTOS] ROBOT core Task is being DELAY! dt = [%f]", &robot_dt);
#endif
        osDelay(ROBOT_TASK_PERIOD_MS);
    }
}

__attribute__((noreturn)) void StartUITASK(void const *argument)
{
    LOGINFO("[freeRTOS] UI Task Start");
    MyUIInit();
    LOGINFO("[freeRTOS] UI Init Done, communication with ref has established");
    for (;;)
    {
        MyUIInit();
        // 每给裁判系统发送一包数据会挂起一次,详见UITask函数的refereeSend()
        UITask();
        osDelay(1); // 即使没有任何UI需要刷新,也挂起一次,防止卡在UITask中无法切换
    }
}
