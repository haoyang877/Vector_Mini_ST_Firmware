#ifndef PLATFORM_CONFIG_H
#define PLATFORM_CONFIG_H

/*
 * [Layer 0] 平台功能裁剪开关单一默认配置头：
 * - 产品级生成的 product_config.h 通过编译器 -include 或 -D 提前覆盖所需开关；
 * - 所有核心 .c 模块禁止各自重复 #ifndef CFG_ENABLE_XXX 默认声明，并统一使用模块边界空桩保持主流程零 #if。
 */

#ifndef CFG_ENABLE_FIELD_WEAKENING
#define CFG_ENABLE_FIELD_WEAKENING 1
#endif

#ifndef CFG_ENABLE_DEADTIME_COMP
#define CFG_ENABLE_DEADTIME_COMP 1
#endif

#ifndef CFG_ENABLE_OBSERVER
#define CFG_ENABLE_OBSERVER 1
#endif

#ifndef CFG_ENABLE_MIT_MODE
#define CFG_ENABLE_MIT_MODE 1
#endif

#ifndef CFG_ENABLE_LOAD_NOTCH
#define CFG_ENABLE_LOAD_NOTCH 1
#endif

#ifndef CFG_ENABLE_LOAD_DOB
#define CFG_ENABLE_LOAD_DOB 1
#endif

#ifndef CFG_ENABLE_COMMISSIONING
#define CFG_ENABLE_COMMISSIONING 1
#endif

#ifndef CFG_ENABLE_DIRECT_DRIVE_HOLD
#define CFG_ENABLE_DIRECT_DRIVE_HOLD 0
#endif

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

#ifndef CFG_ENABLE_SENSOR_SPI_ABS
#define CFG_ENABLE_SENSOR_SPI_ABS 1
#endif

#ifndef CFG_ENABLE_SENSOR_ABZ
#define CFG_ENABLE_SENSOR_ABZ 1
#endif

#ifndef CFG_ENABLE_SENSOR_HALL_SWITCH
#define CFG_ENABLE_SENSOR_HALL_SWITCH 1
#endif

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

#endif /* PLATFORM_CONFIG_H */
