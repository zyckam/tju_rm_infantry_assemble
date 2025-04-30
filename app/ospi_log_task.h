#ifndef OSPILOGTASK_H
#define OSPILOGTASK_H
#include "bsp_ospi_log.h"
void ospi_log_task(void const *argument);
extern catalog_t catalog;
#define LOG_INFO(data) bsp_set_syslog(data, &catalog, strlen(data))
#define PRINT(data, debug) bsp_send_no_log(data, strlen(data), debug)
#endif // OSPILOGTASK_H