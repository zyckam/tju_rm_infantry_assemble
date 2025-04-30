#ifndef BSP_OSPI_LOG_H
#define BSP_OSPI_LOG_H
#include "stdint.h"
#include "struct_typedef.h"

#define MAX_CATALOG 900
#define CATALOG_SIZE 50
#define SYSLOG_SIZE 9040

typedef enum
{

    /*no 0*/
    LOG_READ = 0X01,
    LOG_READ_THIS = 0X02,
    CATALOG_READ = 0X03,
    LOG_CLEAR = 0XFF,

    DEBUG_TASK = 0X11,
    DEBUG_STOP = 0XEE,
    DEBUG_START = 0XEF,

} log_user_id_e;

typedef enum
{
    FLASH_PARA_ZONE = 0,
    FLASH_CATALOG_ZONE,
    FLASH_SYSLOG_ZONE,

} flash_zone_e;
typedef struct
{
    uint8_t user_update;
    uint16_t read_id;
} log_user_info_t;
typedef struct
{
    flash_zone_e zone;
    uint32_t start_address;
    uint32_t end_address;
} flash_table_t;
#pragma pack(1)
typedef struct
{
    uint16_t log_total_index; // 上电读取已经存储了多少个日志
    uint32_t write_point;     // 当前SYSLOG写指针位置

} para_t;

typedef struct
{
    uint16_t syslog_total_index; // 此次日志索引
    uint32_t syslog_write_point; // 此次SYSLOG写指针位置
    uint32_t syslog_size;        // 此次日志大小。留有100字节余量
    char compile_time[32];

} catalog_t;

#pragma pack()
void bsp_log_init(void);
void bsp_get_log_para(para_t *para_get);
void bsp_set_log_para(para_t *para_set);
void bsp_set_catalog(catalog_t *catalog_set);
void bsp_get_catalog(catalog_t *catalog_get);
void bsp_output_log(uint8_t log_type, uint16_t syslog_index);
void bsp_set_syslog(uint8_t *data, catalog_t *catalog_get, uint16_t size);
void bsp_send_no_log(uint8_t *data, uint16_t size, uint8_t flag);
void bsp_clear_total_log();

#endif // BSP_OSPI_LOG_H