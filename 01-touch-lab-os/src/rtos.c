/**
 * @file    rtos.c
 * @brief   轻量级 Cortex-M4F 抢占式安全 RTOS 内核实现
 * @details 核心机制：
 *          1. BASEPRI=0x80 分级临界区（不屏蔽 PVD=0 / USART1=6 / EXTI9_5=7 等高优先中断）；
 *          2. 内核 TCB、调度状态与信号量白名单全部驻留 .kpriv 段（MPU Region 5: 非特权只读）；
 *          3. 非特权线程经 SVC #0..#4 陷入内核，严格校验信号量白名单与用户出参指针边界；
 *          4. PendSV_Handler 支持 FPU S16..S31 惰性保存/恢复、动态 MPU Region 7 (32B) 栈底护栏
 *             与 CONTROL[1:0] 特权级切换（保留 FPCA bit2）。
 */
#include "rtos.h"
#include "app_conf.h"
#include "stm32f407xx_min.h"
#include <string.h>

#define RTOS_STACK_MAGIC 0xA5A55A5AUL /* 任务栈染色魔数，用于水位统计与栈哨兵校验 */
#define RTOS_GUARD_WORDS 8U           /* 栈底预留 8 字 (32 B) 作为 MPU Region 7 硬件禁止访问护栏 */
#define RTOS_MAX_SEMS    8U           /* 可注册白名单信号量上限 */

extern uint8_t _snoinit[]; /* 主 SRAM 结束边界（不含 .noinit），用于 SVC 用户写指针范围校验 */

/* 内核私有运行态（全部放入 .kpriv 段，防止非特权任务直接篡改提权或伪造信号量） */
APP_KPRIV_BSS RtosTCB g_rtos_tasks[RTOS_MAX_TASKS];
APP_KPRIV_BSS uint8_t g_rtos_task_count;

APP_KPRIV_BSS __attribute__((used)) RtosTCB * volatile g_rtos_curr; /* 当前运行任务 TCB */
APP_KPRIV_BSS __attribute__((used)) RtosTCB * volatile g_rtos_next; /* 待切入下一任务 TCB */

APP_KPRIV_BSS volatile uint32_t g_rtos_ctx_switches;  /* 累计上下文切换次数 */
APP_KPRIV_BSS volatile uint8_t  g_rtos_cpu_usage_pct; /* 最近 500ms 窗口 CPU 占用率 (%) */
APP_KPRIV_BSS static volatile uint8_t s_rtos_running; /* 内核是否已启动调度 */

/* Idle 空闲任务栈（MinSizeRel 迁入 CCMRAM）与 CPU 占用率采样窗口 */
APP_STACK_SECTION static uint32_t s_idle_stack[96];
APP_KPRIV_BSS static volatile uint32_t s_idle_ticks;
APP_KPRIV_BSS static volatile uint32_t s_total_ticks;
APP_KPRIV_BSS static uint8_t s_idle_idx;

/* SVC 白名单：仅允许非特权任务操作经 rtos_sem_init() 登记的合法内核信号量 */
APP_KPRIV_BSS static RtosSem *s_reg_sems[RTOS_MAX_SEMS];
APP_KPRIV_BSS static uint8_t  s_reg_sem_cnt;

/* 弱符号钩子：由 data_unit.c 覆盖实现 SVC #4 数据单元分发与 CFI 记分 */
__attribute__((weak)) uint32_t du_svc_handle(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    (void)op; (void)a1; (void)a2; (void)a3;
    return 0U;
}

__attribute__((weak)) void du_inc_cfi_fail(void)
{
}

/* 进入分级临界区：屏蔽优先级数值 >= 8 的中断，允许 PVD(0)/USART1(6)/EXTI9_5(7) 随时抢占 */
static inline uint32_t rtos_crit_enter(void)
{
    uint32_t old, val = (8U << 4);
    __asm volatile ("mrs %0, basepri\nmsr basepri, %1" : "=r"(old) : "r"(val) : "memory");
    return old;
}

/* 退出分级临界区：恢复进入前的 BASEPRI 寄存器 */
static inline void rtos_crit_exit(uint32_t old)
{
    __asm volatile ("msr basepri, %0" :: "r"(old) : "memory");
}

/* 挂起最低优先级 PendSV 异常，请求中断退出后执行任务上下文切换 */
static inline void rtos_trigger_pendsv(void)
{
    SCB->ICSR = SCB_ICSR_PENDSVSET;
    __asm volatile ("dsb\nisb" ::: "memory");
}

/* 查询当前是否处于非特权线程模式（Handler 中断模式 IPSR!=0 始终视作特权） */
uint8_t rtos_in_unprivileged(void)
{
    uint32_t ctrl, ipsr;
    __asm volatile ("mrs %0, control\nmrs %1, ipsr" : "=r"(ctrl), "=r"(ipsr));
    return ((ctrl & 1UL) != 0U && ipsr == 0UL) ? 1U : 0U;
}

/* 任务入口意外返回时的安全兜底陷阱 */
static void rtos_task_exit_trap(void)
{
    for (;;) {
        rtos_delay_ms(1000U);
    }
}

/* 最低优先级空闲任务：执行 WFI 进入 Sleep 休眠抗干扰并降低动态功耗 */
static void rtos_idle_task(void *arg)
{
    (void)arg;
    for (;;) {
        __asm volatile ("wfi");
    }
}

/* 选取最高优先级就绪任务（同优先级按当前任务之后轮转实现时间片公平调度） */
static RtosTCB *rtos_pick_next(void)
{
    RtosTCB *best = &g_rtos_tasks[s_idle_idx];
    uint8_t best_prio = 255U;

    uint8_t i = 0U;
    if (g_rtos_curr) {
        i = (uint8_t)(g_rtos_curr - &g_rtos_tasks[0]) + 1U;
        if (i >= g_rtos_task_count) i = 0U;
    }

    for (uint8_t n = 0U; n < g_rtos_task_count; ++n) {
        if (g_rtos_tasks[i].state == RTOS_TASK_READY && g_rtos_tasks[i].prio < best_prio) {
            best_prio = g_rtos_tasks[i].prio;
            best = &g_rtos_tasks[i];
        }
        if (++i >= g_rtos_task_count) i = 0U;
    }
    return best;
}

static void rtos_schedule_locked(void)
{
    RtosTCB *next = rtos_pick_next();
    if (next != g_rtos_curr) {
        g_rtos_next = next;
        g_rtos_next->run_count++;
        g_rtos_ctx_switches++;
        rtos_trigger_pendsv();
    }
}

void rtos_init(void)
{
    memset(g_rtos_tasks, 0, sizeof(g_rtos_tasks));
    g_rtos_task_count = 0U;
    g_rtos_curr = (RtosTCB *)0;
    g_rtos_next = (RtosTCB *)0;
    g_rtos_ctx_switches = 0U;
    g_rtos_cpu_usage_pct = 0U;
    s_rtos_running = 0U;
    s_idle_ticks = 0U;
    s_total_ticks = 0U;
    s_idle_idx = 0U;
    memset(s_reg_sems, 0, sizeof(s_reg_sems));
    s_reg_sem_cnt = 0U;
}

int32_t rtos_task_create_ex(const char *name, void (*entry)(void *), void *arg,
                            uint32_t *stack_buf, uint32_t stack_words, uint8_t prio, uint8_t privileged)
{
    if (g_rtos_task_count >= RTOS_MAX_TASKS || !entry || !stack_buf ||
        stack_words < 72U || (((uint32_t)stack_buf) & 31UL) != 0U) {
        return -1;
    }

    uint8_t idx = g_rtos_task_count++;
    RtosTCB *tcb = &g_rtos_tasks[idx];

    for (uint32_t i = 0; i < stack_words; ++i) {
        stack_buf[i] = RTOS_STACK_MAGIC;
    }

    /* 8-byte align top of stack */
    uint32_t top = ((uint32_t)(stack_buf + stack_words)) & ~7UL;
    uint32_t *sp = (uint32_t *)top;

    /* Hardware-stacked Cortex-M4 exception frame (8 words) */
    *(--sp) = 0x01000000UL;                  /* xPSR (Thumb bit set) */
    *(--sp) = (uint32_t)entry;               /* PC */
    *(--sp) = (uint32_t)rtos_task_exit_trap; /* LR */
    *(--sp) = 0x12121212UL;                  /* R12 */
    *(--sp) = 0x03030303UL;                  /* R3 */
    *(--sp) = 0x02020202UL;                  /* R2 */
    *(--sp) = 0x01010101UL;                  /* R1 */
    *(--sp) = (uint32_t)arg;                 /* R0 */

    /* Software-saved frame popped by PendSV_Handler: EXC_RETURN + R4..R11 (9 words) */
    *(--sp) = 0xFFFFFFFDUL; /* EXC_RETURN: Thread mode, PSP, basic frame (no FPU yet) */
    *(--sp) = 0x11111111UL; /* R11 */
    *(--sp) = 0x10101010UL; /* R10 */
    *(--sp) = 0x09090909UL; /* R9 */
    *(--sp) = 0x08080808UL; /* R8 */
    *(--sp) = 0x07070707UL; /* R7 */
    *(--sp) = 0x06060606UL; /* R6 */
    *(--sp) = 0x05050505UL; /* R5 */
    *(--sp) = 0x04040404UL; /* R4 */

    tcb->sp           = sp;
#if (APP_ENABLE_UNPRIV_TASKS == 1)
    tcb->control_val  = privileged ? 0x02UL : 0x03UL;
#else
    (void)privileged;
    tcb->control_val  = 0x02UL;
#endif
    tcb->stack_base   = stack_buf;
    tcb->stack_words  = stack_words;
    tcb->name         = name;
    tcb->prio         = prio;
    tcb->state        = RTOS_TASK_READY;
    tcb->sem_acquired = 0U;
    tcb->wake_tick    = 0U;
    tcb->wait_sem     = (RtosSem *)0;
    tcb->run_count    = 0U;
    tcb->alive_tick   = g_sys_ticks;
    tcb->alive_base_ms  = 0U;
    tcb->alive_sleep_ms = 0U;

    return (int32_t)idx;
}

int32_t rtos_task_create(const char *name, void (*entry)(void *), void *arg,
                         uint32_t *stack_buf, uint32_t stack_words, uint8_t prio)
{
    return rtos_task_create_ex(name, entry, arg, stack_buf, stack_words, prio, 1U);
}

uint8_t rtos_is_running(void)
{
    return s_rtos_running;
}

void rtos_systick_hook(void)
{
    if (!s_rtos_running) return;

    uint32_t now = g_sys_ticks;

    /* CPU usage measurement window: 500 ms */
    s_total_ticks++;
    if (g_rtos_curr == &g_rtos_tasks[s_idle_idx]) {
        s_idle_ticks++;
    }
    if (s_total_ticks >= 500U) {
        uint32_t busy = (s_total_ticks > s_idle_ticks) ? (s_total_ticks - s_idle_ticks) : 0U;
        g_rtos_cpu_usage_pct = (uint8_t)((busy * 100U) / s_total_ticks);
        s_total_ticks = 0U;
        s_idle_ticks  = 0U;
    }

    uint32_t key = rtos_crit_enter();
    for (uint8_t i = 0; i < g_rtos_task_count; ++i) {
        RtosTCB *t = &g_rtos_tasks[i];
        if (t->state == RTOS_TASK_DELAYED) {
            if ((int32_t)(now - t->wake_tick) >= 0) {
                t->alive_tick     = now;
                t->alive_sleep_ms = 0U;
                t->state          = RTOS_TASK_READY;
            }
        } else if (t->state == RTOS_TASK_WAIT_SEM && t->wake_tick != 0U) {
            if ((int32_t)(now - t->wake_tick) >= 0) {
                t->wait_sem       = (RtosSem *)0;
                t->wake_tick      = 0U;
                t->sem_acquired   = 0U;
                t->alive_tick     = now;
                t->alive_sleep_ms = 0U;
                t->state          = RTOS_TASK_READY;
            }
        }
    }
    rtos_schedule_locked();
    rtos_crit_exit(key);
}

/* ==================== Privileged Kernel Primitives ==================== */
static void rtos_yield_priv(void)
{
    if (!s_rtos_running) return;
    uint32_t key = rtos_crit_enter();
    rtos_schedule_locked();
    rtos_crit_exit(key);
}

static void rtos_delay_ms_priv(uint32_t ms)
{
    if (!s_rtos_running) {
        uint32_t start = g_sys_ticks;
        while ((uint32_t)(g_sys_ticks - start) < ms) {
            __asm volatile ("wfi");
        }
        return;
    }
    if (g_rtos_curr) {
        g_rtos_curr->alive_tick     = g_sys_ticks;
        g_rtos_curr->alive_sleep_ms = (ms > 4000U) ? 4000U : (uint16_t)ms;
    }
    if (ms == 0U) {
        rtos_yield_priv();
        return;
    }
    uint32_t key = rtos_crit_enter();
    g_rtos_curr->wake_tick = g_sys_ticks + ms;
    g_rtos_curr->state = RTOS_TASK_DELAYED;
    rtos_schedule_locked();
    rtos_crit_exit(key);
}

static void rtos_sem_post_priv(RtosSem *sem)
{
    if (!sem) return;
    uint32_t key = rtos_crit_enter();
    sem->post_total++;

    RtosTCB *wake = (RtosTCB *)0;
    for (uint8_t i = 0; i < g_rtos_task_count; ++i) {
        RtosTCB *t = &g_rtos_tasks[i];
        if (t->state == RTOS_TASK_WAIT_SEM && t->wait_sem == sem) {
            if (!wake || t->prio < wake->prio) {
                wake = t;
            }
        }
    }

    if (wake) {
        wake->wait_sem       = (RtosSem *)0;
        wake->wake_tick      = 0U;
        wake->sem_acquired   = 1U;
        wake->alive_tick     = g_sys_ticks;
        wake->alive_sleep_ms = 0U;
        wake->state          = RTOS_TASK_READY;
        sem->pend_total++;
        if (s_rtos_running) {
            rtos_schedule_locked();
        }
    } else {
        sem->count++;
    }
    rtos_crit_exit(key);
}

/* Returns: 0=timeout/fail, 1=acquired immediately, 2=suspended until woken */
static uint32_t rtos_sem_pend_priv(RtosSem *sem, uint32_t timeout_ms)
{
    if (!sem) return 0U;
    uint32_t key = rtos_crit_enter();
    if (g_rtos_curr) {
        g_rtos_curr->alive_tick = g_sys_ticks;
    }
    if (sem->count > 0U) {
        sem->count--;
        sem->pend_total++;
        g_rtos_curr->sem_acquired   = 1U;
        g_rtos_curr->alive_sleep_ms = 0U;
        rtos_crit_exit(key);
        return 1U;
    }
    if (!s_rtos_running || timeout_ms == 0U) {
        g_rtos_curr->sem_acquired   = 0U;
        g_rtos_curr->alive_sleep_ms = 0U;
        rtos_crit_exit(key);
        return 0U;
    }

    g_rtos_curr->sem_acquired   = 0U;
    g_rtos_curr->wait_sem       = sem;
    g_rtos_curr->wake_tick      = (timeout_ms == 0xFFFFFFFFUL) ? 0U : (g_sys_ticks + timeout_ms);
    g_rtos_curr->alive_sleep_ms = (timeout_ms == 0xFFFFFFFFUL || timeout_ms > 4000U) ? 4000U : (uint16_t)timeout_ms;
    g_rtos_curr->state          = RTOS_TASK_WAIT_SEM;
    rtos_schedule_locked();
    rtos_crit_exit(key);
    return 2U;
}

/* ==================== Public Thread-Safe / Unprivileged APIs ==================== */
void rtos_yield(void)
{
    if (rtos_in_unprivileged()) {
        __asm volatile ("svc #1" ::: "r0", "r1", "r2", "r3", "memory");
    } else {
        rtos_yield_priv();
    }
}

void rtos_delay_ms(uint32_t ms)
{
    if (rtos_in_unprivileged()) {
        register uint32_t r0 __asm("r0") = ms;
        __asm volatile ("svc #0" : "+r"(r0) :: "r1", "r2", "r3", "memory");
    } else {
        rtos_delay_ms_priv(ms);
    }
}

void rtos_sem_init(RtosSem *sem, const char *name, uint32_t initial_count)
{
    if (!sem) return;
    sem->count = initial_count;
    sem->post_total = 0U;
    sem->pend_total = 0U;
    sem->name = name;

    for (uint8_t i = 0U; i < s_reg_sem_cnt; ++i) {
        if (s_reg_sems[i] == sem) return;
    }
    if (s_reg_sem_cnt < RTOS_MAX_SEMS) {
        s_reg_sems[s_reg_sem_cnt++] = sem;
    }
}

static uint8_t rtos_sem_is_valid(const RtosSem *sem)
{
    if (!sem) return 0U;
    for (uint8_t i = 0U; i < s_reg_sem_cnt; ++i) {
        if (s_reg_sems[i] == sem) return 1U;
    }
    return 0U;
}

/* 校验 SVC 用户态写指针范围：仅放行当前任务栈护栏以上区域或主 SRAM [0x20000000, _snoinit)
 * 防止非特权任务发起混淆代理人攻击篡改 .kpriv、.noinit 或外设寄存器 (见 Test H2) */
uint8_t rtos_svc_user_write_ok(uint32_t ptr, uint32_t len)
{
    if (ptr == 0U || len == 0U) return 0U;
    uint32_t end = ptr + len;
    if (end < ptr) return 0U; /* 防止无符号地址回绕溢出 */

    if (g_rtos_curr && g_rtos_curr->stack_base && g_rtos_curr->stack_words > RTOS_GUARD_WORDS) {
        uint32_t stk_lo = (uint32_t)(g_rtos_curr->stack_base + RTOS_GUARD_WORDS);
        uint32_t stk_hi = (uint32_t)(g_rtos_curr->stack_base + g_rtos_curr->stack_words);
        if (ptr >= stk_lo && end <= stk_hi) return 1U;
    }

    uint32_t sram_hi = (uint32_t)_snoinit;
    if (ptr >= 0x20000000UL && end <= sram_hi) return 1U;

    return 0U;
}

/* 校验 SVC 用户态读指针范围：在可写用户区之外额外允许只读 Flash [0x08000000, 0x08100000) */
uint8_t rtos_svc_user_read_ok(uint32_t ptr, uint32_t len)
{
    if (rtos_svc_user_write_ok(ptr, len)) return 1U;
    if (ptr == 0U || len == 0U) return 0U;
    uint32_t end = ptr + len;
    if (end < ptr) return 0U;
    if (ptr >= 0x08000000UL && end <= 0x08100000UL) return 1U;
    return 0U;
}

void rtos_sem_post(RtosSem *sem)
{
    if (rtos_in_unprivileged()) {
        register uint32_t r0 __asm("r0") = (uint32_t)sem;
        __asm volatile ("svc #2" : "+r"(r0) :: "r1", "r2", "r3", "memory");
    } else {
        rtos_sem_post_priv(sem);
    }
}

uint8_t rtos_sem_pend(RtosSem *sem, uint32_t timeout_ms)
{
    uint32_t status;
    if (rtos_in_unprivileged()) {
        register uint32_t r0 __asm("r0") = (uint32_t)sem;
        register uint32_t r1 __asm("r1") = timeout_ms;
        __asm volatile ("svc #3" : "+r"(r0), "+r"(r1) :: "r2", "r3", "memory");
        status = r0;
    } else {
        status = rtos_sem_pend_priv(sem, timeout_ms);
    }
    if (status == 1U) return 1U;
    if (status == 2U) return g_rtos_curr->sem_acquired;
    return 0U;
}

uint32_t rtos_svc_du_call(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    register uint32_t r0 __asm("r0") = op;
    register uint32_t r1 __asm("r1") = a1;
    register uint32_t r2 __asm("r2") = a2;
    register uint32_t r3 __asm("r3") = a3;
    __asm volatile ("svc #4" : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3) :: "memory");
    return r0;
}

/* SVC C 分发器：从入栈异常帧 PC[-2] 提取 SVC 立即数编号并执行白名单校验 */
__attribute__((used)) void rtos_svc_c_handler(uint32_t *frame)
{
    uint8_t svc_num = ((const uint8_t *)frame[6])[-2];
    switch (svc_num) {
        case 0U: /* SVC #0: 毫秒延时 */
            rtos_delay_ms_priv(frame[0]);
            break;
        case 1U: /* SVC #1: 主动让出 CPU */
            rtos_yield_priv();
            break;
        case 2U: /* SVC #2: 释放信号量（须通过白名单校验） */
            if (rtos_sem_is_valid((const RtosSem *)frame[0])) {
                rtos_sem_post_priv((RtosSem *)frame[0]);
            } else {
                du_inc_cfi_fail();
            }
            break;
        case 3U: /* SVC #3: 获取信号量（带超时，须通过白名单校验） */
            if (rtos_sem_is_valid((const RtosSem *)frame[0])) {
                frame[0] = rtos_sem_pend_priv((RtosSem *)frame[0], frame[1]);
            } else {
                du_inc_cfi_fail();
                frame[0] = 0U;
            }
            break;
        case 4U: /* SVC #4: 受保护数据单元统一代理入口 */
            frame[0] = du_svc_handle(frame[0], frame[1], frame[2], frame[3]);
            break;
        default:
            break;
    }
}

/* SVC 汇编跳板：判断触发异常前使用 MSP 还是 PSP，并将硬件帧指针传给 rtos_svc_c_handler */
__attribute__((naked, used)) void SVC_Handler(void)
{
    __asm volatile (
        "tst   lr, #4               \n"
        "ite   eq                   \n"
        "mrseq r0, msp              \n"
        "mrsne r0, psp              \n"
        "b     rtos_svc_c_handler   \n"
    );
}

uint8_t rtos_task_stack_used_pct(uint8_t task_idx)
{
    if (task_idx >= g_rtos_task_count) return 0U;
    RtosTCB *t = &g_rtos_tasks[task_idx];
    if (t->stack_words <= RTOS_GUARD_WORDS) return 100U;
    uint32_t eff_words = t->stack_words - RTOS_GUARD_WORDS;
    uint32_t free_words = 0U;
    while (free_words < eff_words && t->stack_base[RTOS_GUARD_WORDS + free_words] == RTOS_STACK_MAGIC) {
        free_words++;
    }
    uint32_t used = eff_words - free_words;
    return (uint8_t)((used * 100U) / eff_words);
}

uint8_t rtos_check_stack_sentinels(void)
{
    for (uint8_t i = 0U; i < g_rtos_task_count; ++i) {
        RtosTCB *t = &g_rtos_tasks[i];
        if (!t->stack_base || t->stack_words < (RTOS_GUARD_WORDS + 4U)) {
            continue;
        }
        /* Skip [0..7] which is hardware-protected AP=0 by MPU Region 7; inspect [8..9] just above guard */
        if (t->stack_base[RTOS_GUARD_WORDS] != RTOS_STACK_MAGIC ||
            t->stack_base[RTOS_GUARD_WORDS + 1U] != RTOS_STACK_MAGIC) {
            return 0U;
        }
    }
    return 1U;
}

void rtos_task_set_wdg(int32_t task_id, uint16_t base_timeout_ms)
{
    if (task_id < 0 || (uint32_t)task_id >= g_rtos_task_count) return;
    uint32_t key = rtos_crit_enter();
    g_rtos_tasks[task_id].alive_base_ms  = base_timeout_ms;
    g_rtos_tasks[task_id].alive_tick     = g_sys_ticks;
    g_rtos_tasks[task_id].alive_sleep_ms = 0U;
    rtos_crit_exit(key);
}

int32_t rtos_check_tasks_alive(uint32_t now_ms)
{
#if (APP_ENABLE_TASK_WDG == 1)
    for (uint8_t i = 0U; i < g_rtos_task_count; ++i) {
        RtosTCB *t = &g_rtos_tasks[i];
        if (t->alive_base_ms == 0U) continue;
        uint32_t limit = (uint32_t)t->alive_base_ms + (uint32_t)t->alive_sleep_ms;
        if ((uint32_t)(now_ms - t->alive_tick) > limit) {
            return (int32_t)i;
        }
    }
#else
    (void)now_ms;
#endif
    return -1;
}

const char *rtos_state_str(RtosTaskState st)
{
    switch (st) {
        case RTOS_TASK_READY:    return "READY";
        case RTOS_TASK_DELAYED:  return "DELAY";
        case RTOS_TASK_WAIT_SEM: return "WAIT ";
        default:                 return "---- ";
    }
}

void rtos_start(void)
{
    /* Create lowest-priority idle task in unprivileged mode */
    int32_t id = rtos_task_create_ex("Idle", rtos_idle_task, (void *)0,
                                     s_idle_stack, sizeof(s_idle_stack) / sizeof(s_idle_stack[0]), 7U, 0U);
    if (id < 0) return;
    s_idle_idx = (uint8_t)id;

    __asm volatile ("cpsid i" ::: "memory");
    g_rtos_curr = (RtosTCB *)0;
    g_rtos_next = rtos_pick_next();
    g_rtos_next->run_count = 1U;
    s_rtos_running = 1U;

    /* Set PSP = 0 as first-switch sentinel, switch to PendSV */
    __asm volatile (
        "movs r0, #0\n"
        "msr psp, r0\n"
        ::: "r0", "memory"
    );
    rtos_trigger_pendsv();
    __asm volatile ("cpsie i" ::: "memory");

    for (;;) {
        __asm volatile ("nop");
    }
}

/*
 * Cortex-M4F Hardware-FPU-Aware Context Switcher with CONTROL[1:0] Privilege Isolation
 * and Dynamic MPU Region 7 Stack-Bottom Guard (32 B AP=0)
 * Stack layout saved by PendSV (lowest address -> highest address):
 *   [R4..R11] (8 words), [EXC_RETURN] (1 word), [optional S16..S31] (16 words), [HW frame]
 */
#if (APP_ENABLE_MPU == 1)
#define PENDSV_MPU_GUARD_ASM \
    "ldr   r1, =0xE000ED98        \n" \
    "ldr   r2, [r3, #8]           \n" \
    "bic   r2, r2, #0x1F          \n" \
    "orr   r2, r2, #0x17          \n" \
    "str   r2, [r1, #4]           \n" \
    "ldr   r2, =0x10000009        \n" \
    "str   r2, [r1, #8]           \n"
#else
#define PENDSV_MPU_GUARD_ASM ""
#endif

__attribute__((naked, used)) void PendSV_Handler(void)
{
    __asm volatile (
        "movs  r1, #0x80                \n"
        "msr   basepri, r1              \n"
        "mrs   r0, psp                  \n"
        "cbz   r0, pendsv_restore       \n" /* First context switch: skip save */

        /* Save callee-saved FPU registers S16-S31 if task used FPU (EXC_RETURN bit 4 == 0) */
        "tst   lr, #0x10                \n"
        "it    eq                       \n"
        "vstmdbeq r0!, {s16-s31}        \n"

        /* Save EXC_RETURN (lr) and R4-R11 */
        "stmdb r0!, {r4-r11, lr}        \n"

        /* Store updated SP into g_rtos_curr->sp */
        "ldr   r1, =g_rtos_curr         \n"
        "ldr   r2, [r1]                 \n"
        "str   r0, [r2]                 \n"

    "pendsv_restore:                    \n"
        /* g_rtos_curr = g_rtos_next */
        "ldr   r1, =g_rtos_curr         \n"
        "ldr   r2, =g_rtos_next         \n"
        "ldr   r3, [r2]                 \n"
        "str   r3, [r1]                 \n"

        /* Load next task SP */
        "ldr   r0, [r3]                 \n"

        /* Restore R4-R11 and EXC_RETURN */
        "ldmia r0!, {r4-r11, lr}        \n"

        /* Restore S16-S31 if next task used FPU (EXC_RETURN bit 4 == 0) */
        "tst   lr, #0x10                \n"
        "it    eq                       \n"
        "vldmiaeq r0!, {s16-s31}        \n"

        /* Update MPU Region 7 to guard next task stack_base[0..31B] */
        PENDSV_MPU_GUARD_ASM

        /* Switch CONTROL[1:0] privilege level while preserving FPCA (bit 2) */
        "ldr   r1, [r3, #4]             \n"
        "mrs   r2, control              \n"
        "bic   r2, r2, #3               \n"
        "orr   r2, r2, r1               \n"
        "msr   control, r2              \n"
        "isb                            \n"

        "msr   psp, r0                  \n"
        "movs  r1, #0                   \n"
        "msr   basepri, r1              \n"
        "bx    lr                       \n"
    );
}
