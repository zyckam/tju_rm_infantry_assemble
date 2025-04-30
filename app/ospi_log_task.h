#ifndef OSPILOGTASK_H
#define OSPILOGTASK_H
#include "bsp_ospi_log.h"

typedef enum
{
    M1_HEAT = 0,
    M2_HEAT,
    M3_HEAT,
    M4_HEAT,
    M5_HEAT,
    M6_HEAT,
    M7_HEAT,
    M8_HEAT,
    LOG_NUM
} log_time_type_e;
void ospi_log_task(void const *argument);
extern catalog_t catalog;
#define LOG_INFO(data) bsp_set_syslog(data, &catalog, strlen(data))
#define PRINT(data, debug) bsp_send_no_log(data, strlen(data), debug)
#endif // OSPILOGTASK_H