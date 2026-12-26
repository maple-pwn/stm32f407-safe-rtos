/**
 * @file    rtos.h
 * @brief   轻量级 Cortex-M4F 抢占式安全 RTOS 内核头文件（实验 3.16 ~ 3.22 + 非特权隔离）
 * @details 支持 8 任务抢占调度、计数信号量、BASEPRI=0x80 分级临界区、FPU 惰性上下文切换、
 *          单特权/非特权线程隔离、MPU Region 7 动态栈底护栏、SVC #0..#4 安全桥接与任务存活看门狗。
 */
#ifndef RTOS_H
#define RTOS_H

#include <stdint.h>

/* 最大可创建任务槽位总数（含 Idle 空闲任务） */
#define RTOS_MAX_TASKS 8U

/* 任务调度状态机枚举 */
typedef enum {
    RTOS_TASK_UNUSED = 0, /* 槽位未分配 */
    RTOS_TASK_READY,      /* 就绪或正在运行 */
    RTOS_TASK_DELAYED,    /* 延时休眠中（等待 wake_tick 到期） */
    RTOS_TASK_WAIT_SEM    /* 阻塞等待信号量（带可选超时） */
} RtosTaskState;

/* 计数信号量结构体（存放于 .kpriv 段防止非特权任务伪造计数值） */
typedef struct {
    volatile uint32_t count;      /* 当前可用信号量计数 */
    volatile uint32_t post_total; /* 累计释放 (post) 次数统计 */
    volatile uint32_t pend_total; /* 累计成功获取 (pend) 次数统计 */
    const char       *name;       /* 信号量名称（调试与 UI 显示） */
} RtosSem;

/* 任务控制块 (TCB) —— 前 3 个字段偏移被 PendSV_Handler 汇编硬编码引用，严禁调整顺序！ */
typedef struct {
    uint32_t     *sp;             /* 偏移 0: 任务私有栈 PSP 指针（PendSV 汇编硬编码 [r2]/[r3]） */
    uint32_t      control_val;    /* 偏移 4: CONTROL[1:0] 权限值 (0x02=特权PSP, 0x03=非特权PSP) */
    uint32_t     *stack_base;     /* 偏移 8: 任务栈底地址（PendSV 汇编写入 MPU Region 7 做 32B 护栏） */
    uint32_t      stack_words;    /* 任务栈总字数 (4 B/word) */
    const char   *name;           /* 任务名称字符串 */
    uint8_t       prio;           /* 静态优先级（数值越小优先级越高，0 最高，7 为 Idle） */
    RtosTaskState state;          /* 当前任务状态 */
    volatile uint8_t sem_acquired;/* 唤醒标志：1=成功获取信号量，0=超时唤醒 */
    uint32_t      wake_tick;      /* 延时/超时唤醒目标 SysTick 计数值 */
    RtosSem      *wait_sem;       /* 当前等待的信号量指针（仅 WAIT_SEM 态有效） */
    uint32_t      run_count;      /* 累计被调度切入运行次数 */
    uint32_t      alive_tick;     /* 最近一次喂活/唤醒的 SysTick 时间戳 */
    uint16_t      alive_base_ms;  /* 任务存活看门狗基础超时预算 (0=不监控) */
    uint16_t      alive_sleep_ms; /* 主动进入延时/等待信号量时自动叠加的睡眠宽限期 */
} RtosTCB;

/* 内核公开观测状态（驻留 .kpriv 段：特权 RW / 非特权只读） */
extern RtosTCB g_rtos_tasks[RTOS_MAX_TASKS];
extern uint8_t g_rtos_task_count;
extern volatile uint32_t g_rtos_ctx_switches;
extern volatile uint8_t  g_rtos_cpu_usage_pct;

/* 内核生命周期与任务调度 API */
void    rtos_init(void);
int32_t rtos_task_create(const char *name, void (*entry)(void *), void *arg,
                         uint32_t *stack_buf, uint32_t stack_words, uint8_t prio);
int32_t rtos_task_create_ex(const char *name, void (*entry)(void *), void *arg,
                            uint32_t *stack_buf, uint32_t stack_words, uint8_t prio, uint8_t privileged);
void    rtos_start(void);
uint8_t rtos_is_running(void);
uint8_t rtos_in_unprivileged(void);
void    rtos_yield(void);
void    rtos_delay_ms(uint32_t ms);

/* 信号量同步 API（非特权线程自动经 SVC #2/#3 陷入内核并校验白名单） */
void    rtos_sem_init(RtosSem *sem, const char *name, uint32_t initial_count);
void    rtos_sem_post(RtosSem *sem);
uint8_t rtos_sem_pend(RtosSem *sem, uint32_t timeout_ms); /* 返回 1=成功获取，0=超时 */

/* SVC #4 数据单元特权桥接入口 */
uint32_t rtos_svc_du_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);
uint32_t du_svc_handle(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3);

/* 栈水位探测、哨兵校验与状态文本 */
uint8_t rtos_task_stack_used_pct(uint8_t task_idx);
uint8_t rtos_check_stack_sentinels(void);
const char *rtos_state_str(RtosTaskState st);

/* 无侵入任务存活看门狗与 SVC 指针边界校验（防混淆代理人攻击） */
void    rtos_task_set_wdg(int32_t task_id, uint16_t base_timeout_ms);
int32_t rtos_check_tasks_alive(uint32_t now_ms);
uint8_t rtos_svc_user_write_ok(uint32_t ptr, uint32_t len);
uint8_t rtos_svc_user_read_ok(uint32_t ptr, uint32_t len);

#endif /* RTOS_H */
