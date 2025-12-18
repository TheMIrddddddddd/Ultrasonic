/**
 * @file    main.c
 * @brief   超声波液位测量系统
 * @author  Refactored with elegant C style
 */

#include "timer.h"
#include "init.h"
#include "led.h"
#include "seg.h"
#include "key.h"
#include "stdio.h"
#include "string.h"
#include "ds1302.h"
#include "onewire.h"
#include "ultrasonic.h"
#include "uart.h"
#include "stdlib.h"

/* ═══════════════════════════════════════════════════════════════════════════
 *  Constants & Types
 * ═══════════════════════════════════════════════════════════════════════════ */

#define PI          3.14f
#define NELEMS(x)   (sizeof(x) / sizeof((x)[0]))

/* 滤波器配置 */
#define FILTER_SIZE 3  /* 中值滤波窗口 */

/* 硬件锁存器 */
#define HW_LATCH(sel, val)  do { P0=(val); P2=(P2&0x1F)|(sel); P2&=0x1F; } while(0)
#define HW_RELAY(on)        HW_LATCH(0xA0, (on) ? 0x10 : 0x00)

/* 参数定义 */
typedef struct {
    const char *name;
    float       init;
    char        fmt;    /* 'i'=整数, 'f'=浮点 */
} ParamDef;

static ParamDef code PARAMS[] = {
    { "H1", 1.0f, 'f' },    /* 液位上限 */
    { "H2", 0.1f, 'f' },    /* 液位下限 */
    { "S",  2.0f, 'i' },    /* 容器类型: 0球/1柱/2方 */
    { "r",  1.0f, 'f' },    /* 半径 */
    { "L",  1.0f, 'f' },    /* 长度 */
    { "W",  1.0f, 'f' },    /* 宽度 */
    { "H",  1.0f, 'f' },    /* 高度 */
};

enum { H1, H2, S, R, L, W, H, PARAM_N };

/* 容器类型 */
enum { SPHERE, CYLINDER, CUBOID };

/* 界面与报警状态 */
enum { VIEW_DATA, VIEW_PARAM };
enum { PAGE_TIME, PAGE_LEVEL, PAGE_VOL };
enum { OK, OVER, UNDER };

/* ═══════════════════════════════════════════════════════════════════════════
 *  System State
 * ═══════════════════════════════════════════════════════════════════════════ */

static float xdata val[PARAM_N];        /* 参数值 */
float xdata g_temp;                     /* 温度 (超声波模块引用) */

static struct {
    float temp, level, volume;
    int   space;
} xdata measure;

static struct {
    unsigned char view, page, alarm;
} ui = { VIEW_DATA, PAGE_TIME, OK };

static unsigned char xdata rtc[3] = { 23, 59, 50 };
static unsigned char xdata seg_txt[16];
static unsigned char seg_buf[8], pos;
static unsigned char ucLed;

/* 按键 */
static unsigned char key_now, key_edge, key_last;

/* 串口 */
static unsigned char xdata rx_buf[32];
static unsigned char rx_len, rx_done;

/* 定时 */
static unsigned char tk_led, tk_seg, tk_key;

/* 超声波滤波器 */
static unsigned int xdata filter_buf[FILTER_SIZE];
static unsigned char filter_idx = 0;

/* 超声波超时处理 */
#define TIMEOUT_THRESHOLD 3       /* 连续超时次数阈值 */
#define TIMEOUT_VALUE     9999    /* 超时返回值 */
static unsigned int xdata last_valid_dist = 0;  /* 上一次有效距离 */
static unsigned char timeout_cnt = 0;           /* 连续超时计数 */

/* ═══════════════════════════════════════════════════════════════════════════
 *  Utility Functions
 * ═══════════════════════════════════════════════════════════════════════════ */

/* 中值滤波 */
static unsigned int median_filter(unsigned int raw)
{
    unsigned int a, b, c, mid;

    /* 存入环形缓冲区 */
    filter_buf[filter_idx] = raw;
    filter_idx = (filter_idx + 1) % FILTER_SIZE;

    /* 取3个值 */
    a = filter_buf[0];
    b = filter_buf[1];
    c = filter_buf[2];

    /* 求中值 */
    if ((a >= b && a <= c) || (a <= b && a >= c)) mid = a;
    else if ((b >= a && b <= c) || (b <= a && b >= c)) mid = b;
    else mid = c;

    return mid;
}

/* 参数名匹配 */
static int param_lookup(char a, char b)
{
    int i;
    for (i = 0; i < PARAM_N; i++) {
        const char *n = PARAMS[i].name;
        if (n[0] == a && (n[1] == 0 || n[1] == b))
            return i;
    }
    return -1;
}

/* 体积计算 - 返回 {液体体积, 容器总容积} */
static void calc_volume(float lv, float *vol, float *cap)
{
    float r = val[R], l = val[L], w = val[W], h = val[H];

    switch ((int)val[S]) {
    case SPHERE:
        *vol = PI / 3.0f * lv * lv * (3 * r - lv);
        *cap = 4.0f / 3.0f * PI * r * r * r;
        break;
    case CYLINDER:
        *vol = PI * r * r * lv;
        *cap = PI * r * r * h;
        break;
    default: /* CUBOID */
        *vol = l * w * lv;
        *cap = l * w * h;
        break;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Display Renderers (表驱动)
 * ═══════════════════════════════════════════════════════════════════════════ */

static void render_time(void)
{
    sprintf(seg_txt, "%02d-%02d-%02d", (int)rtc[0], (int)rtc[1], (int)rtc[2]);
}

static void render_level(void)
{
    int temp = (int)measure.temp;
    int lv_x100, lv_int, lv_frac;

    /* 一次性浮点转整数，避免多次浮点运算 */
    lv_x100 = (int)(measure.level * 100);  /* 转为 xx.xx cm */
    lv_int = lv_x100 / 100;
    lv_frac = lv_x100 % 100;

    /* 动态格式：确保总长度 = 8 字符 */
    if (lv_int < 10) {
        sprintf(seg_txt, "%2d- %d.%02d", temp, lv_int, lv_frac);
    } else if (lv_int < 100) {
        lv_frac /= 10;  /* 保留1位小数 */
        sprintf(seg_txt, "%2d-%2d.%d", temp, lv_int, lv_frac);
    } else {
        sprintf(seg_txt, "%2d- %3d", temp, lv_int);
    }
}

static void render_vol(void)
{
    int sp = measure.space;
    int vol_x100, vol_int, vol_frac;

    /* 一次性浮点转整数，避免多次浮点运算 */
    vol_x100 = (int)(measure.volume * 100);
    vol_int = vol_x100 / 100;
    vol_frac = vol_x100 % 100;

    /* 动态格式：确保总长度 = 8 字符 */
    if (vol_int < 10) {
        sprintf(seg_txt, "%2d- %d.%02d", sp, vol_int, vol_frac);
    } else if (vol_int < 100) {
        vol_frac /= 10;  /* 保留1位小数 */
        sprintf(seg_txt, "%2d-%2d.%d", sp, vol_int, vol_frac);
    } else if (vol_int < 1000) {
        sprintf(seg_txt, "%2d- %3d", sp, vol_int);
    } else {
        sprintf(seg_txt, "%2d-%4d", sp, vol_int);
    }
}

static void (*code RENDERERS[])(void) = { render_time, render_level, render_vol };

static void render_param(void)
{
    int i = ui.page;
    int v_x10, v_int, v_frac;

    if (PARAMS[i].fmt == 'i') {
        sprintf(seg_txt, "P%d     %d", i + 1, (int)val[i]);
    } else {
        /* 一次性浮点转整数 */
        v_x10 = (int)(val[i] * 10);
        v_int = v_x10 / 10;
        v_frac = v_x10 % 10;
        sprintf(seg_txt, "P%d   %d.%d", i + 1, v_int, v_frac);
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Core Logic
 * ═══════════════════════════════════════════════════════════════════════════ */

static void sample_sensors(void)
{
    unsigned int raw_dist;
    float dist, vol, cap;

    Read_Rtc(rtc);
    g_temp = measure.temp = rd_temperature() / 16.0f;

    /* 超声波采样 */
    raw_dist = wave_recv();

    /* 超时过滤：单次超时使用上一次有效值，连续超时才真正超时 */
    if (raw_dist == TIMEOUT_VALUE) {
        timeout_cnt++;
        if (timeout_cnt < TIMEOUT_THRESHOLD && last_valid_dist > 0) {
            raw_dist = last_valid_dist;  /* 使用上一次有效值 */
        }
    } else {
        timeout_cnt = 0;
        last_valid_dist = raw_dist;      /* 保存有效值 */
    }

    /* 中值滤波 */
    dist = median_filter(raw_dist) / 100.0f;

    measure.level = val[H] - dist;
    if (measure.level < 0) measure.level = 0;

    calc_volume(measure.level, &vol, &cap);
    measure.volume = vol;
    measure.space = (cap > 0) ? (int)((cap - vol) / cap * 100) : 0;
}

static void check_alarm(void)
{
    unsigned char st = OK;
    int lv_x100, lv_int, lv_frac;

    if (measure.level > val[H1])      st = OVER;
    else if (measure.level < val[H2]) st = UNDER;

    if (st != OK && st != ui.alarm) {
        /* 一次性浮点转整数 */
        lv_x100 = (int)(measure.level * 100);
        lv_int = lv_x100 / 100;
        lv_frac = lv_x100 % 100;
        sprintf(seg_txt, "[%d,%02d%02d%02d,%d.%02d]\r\n",
                (st == OVER) ? 500 : 501,
                (int)rtc[0], (int)rtc[1], (int)rtc[2], lv_int, lv_frac);
        uart_send_string(seg_txt);
    }
    ui.alarm = st;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Task Handlers
 * ═══════════════════════════════════════════════════════════════════════════ */

static void task_led(void)
{
    if (tk_led) return;
    tk_led = 100;

    /* 防止 ui.page 越界（内存破坏保护） */
    if (ui.view == VIEW_DATA) {
        if (ui.page > 2) ui.page = 0;
        ucLed = (1 << ui.page);
    } else {
        ucLed = 0;
    }

    if (ui.alarm) ucLed |= 0x10;

    HW_RELAY(ui.alarm);
}

static void task_seg(void)
{
    if (tk_seg) return;
    tk_seg = 100;

    sample_sensors();
    check_alarm();

    if (ui.view == VIEW_DATA) {
        /* 防止数组越界 */
        if (ui.page > 2) ui.page = 0;
        RENDERERS[ui.page]();
    } else {
        render_param();
    }

    Seg_Tran(seg_txt, seg_buf);
}

static void task_key(void)
{
    if (tk_key) return;
    tk_key = 50;

    key_now  = Key_Read();
    key_edge = key_now & (key_now ^ key_last);
    key_last = key_now;

    if (key_edge == 4) {                /* S4: 主界面切换 */
        /* 仅在时间页或参数界面时允许切换 */
        if (ui.view == VIEW_PARAM || (ui.view == VIEW_DATA && ui.page == PAGE_TIME)) {
            ui.view ^= 1;
            ui.page = 0;
        }
    }
    if (key_edge == 5) {                /* S5: 子页切换 */
        ui.page++;
        if (ui.view == VIEW_DATA && ui.page > 2)
            ui.page = 0;
        if (ui.view == VIEW_PARAM && ui.page >= PARAM_N)
            ui.page = 0;
    }
}

static void task_uart(void)
{
    int i, idx;
    float v;

    if (!rx_done) return;
    rx_done = 0;

    /* (T:HHMMSS) 设置时间 */
    if (rx_buf[1] == 'T' && rx_buf[2] == ':') {
        rtc[0] = (rx_buf[3] - '0') * 10 + (rx_buf[4] - '0');
        rtc[1] = (rx_buf[5] - '0') * 10 + (rx_buf[6] - '0');
        rtc[2] = (rx_buf[7] - '0') * 10 + (rx_buf[8] - '0');
        uart_send_string((rtc[0] < 24 && rtc[1] < 60 && rtc[2] < 60)
                         ? (Set_Rtc(rtc), "OK\r\n") : "ERROR\r\n");
        goto fin;
    }

    idx = param_lookup(rx_buf[1], rx_buf[2]);

    /* (XX,?) 查询 */
    if (rx_buf[3] == '?' || rx_buf[4] == '?') {
        if (idx < 0) { uart_send_string("ERROR\r\n"); goto fin; }
        if (PARAMS[idx].fmt == 'i') {
            sprintf(rx_buf, "(%s,%d)\r\n", PARAMS[idx].name, (int)val[idx]);
        } else {
            /* 一次性浮点转整数 */
            int v_x10 = (int)(val[idx] * 10);
            int v_int = v_x10 / 10;
            int v_frac = v_x10 % 10;
            sprintf(rx_buf, "(%s,%d.%d)\r\n", PARAMS[idx].name, v_int, v_frac);
        }
        uart_send_string(rx_buf);
        goto fin;
    }

    /* (XX,值) 设置 */
    for (i = 0; i < rx_len && rx_buf[i] != ','; i++);
    v = atof((char *)&rx_buf[i + 1]);

    if (idx < 0 || (idx == S && ((int)v < 0 || (int)v > 2))) {
        uart_send_string("ERROR\r\n");
    } else {
        val[idx] = v;
        uart_send_string("OK\r\n");
    }

fin:
    rx_len = 0;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Interrupts
 * ═══════════════════════════════════════════════════════════════════════════ */

void Timer1_Isr(void) interrupt 3
{
    if (tk_led) tk_led--;
    if (tk_seg) tk_seg--;
    if (tk_key) tk_key--;

    Seg_Disp(seg_buf, pos);
    if (++pos == 8) pos = 0;
    Led_Disp(ucLed);
}

void Uart_Isr(void) interrupt 4
{
    if (RI) {
        RI = 0;
        if (rx_len < sizeof(rx_buf) - 1) {
            rx_buf[rx_len++] = SBUF;
            if (SBUF == ')') rx_done = 1;
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Entry Point
 * ═══════════════════════════════════════════════════════════════════════════ */

void main(void)
{
    int i;

    Cls_Peripheral();
    Timer1_Init();
    Uart1_Init();
    EA = 1;

    for (i = 0; i < PARAM_N; i++)
        val[i] = PARAMS[i].init;

    Set_Rtc(rtc);
    rd_temperature();

    for (;;) {
        task_led();
        task_seg();
        task_key();
        task_uart();
    }
}
