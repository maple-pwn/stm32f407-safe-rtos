/**
 * @file    touch_gt9xx.h
 * @brief   GT5688 / GT9xx 系列五点电容触摸屏软件 I2C 驱动接口
 * @details 硬件锁定铁律：霸天虎实板芯片为 GT5688，8-bit 写地址 0xBA，
 *          配合 ILI9806G scan_mode=5 时坐标映射锁定 swap_xy=1, inv_x=0, inv_y=0。
 */
#ifndef TOUCH_GT9XX_H
#define TOUCH_GT9XX_H

#include <stdint.h>

/* 最多同时识别的触控点数 */
#define TOUCH_MAX_POINTS 5U

/* 单点触控采样数据 */
typedef struct {
    uint8_t  id;   /* 追踪 ID (0..4) */
    uint16_t x;    /* 映射后的横屏 X 坐标 (0..853) */
    uint16_t y;    /* 映射后的横屏 Y 坐标 (0..479) */
    uint16_t size; /* 触摸接触面积/压力估计值 */
} TouchPoint;

/* 一帧多点触控快照（UI 侧影子副本 s_ts 须置主 SRAM 以通过 SVC #4 指针校验） */
typedef struct {
    uint8_t    count;                  /* 当前有效触控点数 (0..5) */
    TouchPoint pts[TOUCH_MAX_POINTS];  /* 各触点详情数组 */
} TouchState;

/* 触摸芯片探测信息与坐标映射参数（存放于 CCMRAM） */
typedef struct {
    uint8_t  detected;      /* 1=探测成功，0=未检测到芯片 */
    uint8_t  i2c_addr;      /* 8-bit 写地址：0xBA 或 0x28 */
    char     product_id[5]; /* 芯片产品 ID ASCII 串，如 "5688"、"911" */
    uint16_t fw_ver;        /* 触摸固件版本号 */
    uint16_t native_xmax;   /* 硬件原始 X 最大分辨率 */
    uint16_t native_ymax;   /* 硬件原始 Y 最大分辨率 */
    uint8_t  swap_xy;       /* 坐标交换开关（本板锁定 1） */
    uint8_t  inv_x;         /* X 轴翻转开关（本板锁定 0） */
    uint8_t  inv_y;         /* Y 轴翻转开关（本板锁定 0） */
} TouchInfo;

extern TouchInfo g_touch_info;

/* 硬件复位探测与初始化触摸控制器（返回 1=成功，0=失败） */
uint8_t touch_init(void);

/* 扫描当前触控状态（自适应 1B 状态查询 -> 多点数据读取，并屏蔽左侧 x<214 区域） */
uint8_t touch_scan(TouchState *state);

/* 运行期动态修改坐标映射参数（仅在标定调试时使用） */
void touch_set_transform(uint8_t swap_xy, uint8_t inv_x, uint8_t inv_y);

#endif /* TOUCH_GT9XX_H */
