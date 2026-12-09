// 开发新功能时可以使用本任务进行功能测试

#include "develop_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "remote_control.h"

const Sbus_t* SBUS;
const RC_ctrl_t* RC_CTRL;

void develop_task(void const * pvParameters)
{
    (void)pvParameters;
    vTaskDelay(500);

    SBUS = get_sbus_point();
    RC_CTRL = get_remote_control_point();

    while (1)
    {
        vTaskDelay(10);
    }
}
