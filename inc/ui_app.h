/**
 * @file    ui_app.h
 * @brief   右侧 3/4 视口 (640x480, UI_X0=214) 高安全电子密码控制器 (VaultGuard F407) 低像素触控 UI
 * @details 左侧 1/4 (x=0..213) 恒为纯黑且屏蔽触摸；全部 5 个产品化页面仅通过受保护的
 *          data_unit 内存接口读写状态（经 SVC #4 陷入内核），绝不直接访问外设寄存器。
 */
#ifndef UI_APP_H
#define UI_APP_H

#include <stdint.h>

/* 5 个电子密码控制器产品化功能页面枚举 */
typedef enum {
    PAGE_VAULT = 0,    /* 首页：密码锁控主面板 + 8 位暗显数码管 + 可洗牌 4x4 键盘 */
    PAGE_PASSWD,       /* 改密：3 步安全口令修改（原密/新密/二次确认）与 UID 挑战码鉴权 */
    PAGE_ENV_LOCK,     /* 防拆控：环境温度/光敏/门磁监测与权限联锁执行器 */
    PAGE_AUDIT_LOG,    /* 审计：USART1 安全审计日志 + RTOS 任务水位与信号量监控 */
    PAGE_SAFETY_SEC    /* 安全测：TMR/MPU/Class B 遥测、一键故障注入与非阻塞蜂鸣测试 */
} UiPage;

/* 全局 UI 观测变量（供 HIL 脚本与监控页读取） */
extern volatile UiPage   g_ui_page;     /* 当前激活页面编号 */
extern volatile uint32_t g_ui_frames;   /* 累计刷新帧计数 */
extern volatile uint8_t  g_demo_active; /* 兼容保留标志 */

/* 初始化 UI 状态并清黑左侧 1/4 屏蔽区（由非特权 Task_UI 启动时调用） */
void ui_app_init(void);

/* 周期 UI 刷新与触控派发步进（由非特权 Task_UI 每 15 ms 调用） */
void ui_app_step(void);

#endif /* UI_APP_H */
