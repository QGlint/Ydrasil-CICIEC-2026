/*
Copyright 2018 Embedded Microprocessor Benchmark Consortium (EEMBC)

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.

Original Author: Shay Gal-on
*/

#include "coremark.h"

#include <finsh.h>
#include <rthw.h>
#include <stdarg.h>
#include <stdio.h>

#include "board.h"
#include "monitor_bus.h"
#include "sensor.h"

#define TEAM_ID_CAPACITY             32U
#define COREMARK_MONITOR_TIMEOUT     1000000U
#define COREMARK_LED_TEST_DEFAULT_MS 1000U

#if VALIDATION_RUN
volatile ee_s32 seed1_volatile = 0x3415;
volatile ee_s32 seed2_volatile = 0x3415;
volatile ee_s32 seed3_volatile = 0x66;
#elif PROFILE_RUN
volatile ee_s32 seed1_volatile = 0x8;
volatile ee_s32 seed2_volatile = 0x8;
volatile ee_s32 seed3_volatile = 0x8;
#else
volatile ee_s32 seed1_volatile = 0x0;
volatile ee_s32 seed2_volatile = 0x0;
volatile ee_s32 seed3_volatile = 0x66;
#endif

volatile ee_s32 seed4_volatile = ITERATIONS;
volatile ee_s32 seed5_volatile = 0;
ee_u32 default_num_contexts = 1;

static CORETIMETYPE stop_ticks;
static rt_base_t benchmark_irq_level;
static rt_bool_t benchmark_irq_locked;
static rt_bool_t monitor_started;
static rt_bool_t monitor_transition_failed;
static char team_id[TEAM_ID_CAPACITY] = COREMARK_TEAM_ID;

static int set_monitor_state(ee_u32 control, ee_u32 expected)
{
    ee_u32 timeout = COREMARK_MONITOR_TIMEOUT;

    YDRASIL_SYSCTRL_CM_CTRL = control;
    while ((YDRASIL_SYSCTRL_CM_STATUS & 1U) != expected && timeout != 0U)
    {
        timeout--;
    }
    return timeout == 0U ? -RT_ETIMEOUT : RT_EOK;
}

static CORETIMETYPE read_monitor_cycles(void)
{
    ee_u32 high_before;
    ee_u32 low;
    ee_u32 high_after;

    do
    {
        high_before = YDRASIL_SYSCTRL_CM_CYC_HI;
        low = YDRASIL_SYSCTRL_CM_CYC_LO;
        high_after = YDRASIL_SYSCTRL_CM_CYC_HI;
    } while (high_before != high_after);

    return ((CORETIMETYPE)high_after << 32) | low;
}

void start_time(void)
{
    benchmark_irq_level = rt_hw_interrupt_disable();
    benchmark_irq_locked = RT_TRUE;
    monitor_started = set_monitor_state(1U, 1U) == RT_EOK;
    monitor_transition_failed = monitor_started == RT_FALSE;
    stop_ticks = 0U;
}

void stop_time(void)
{
    if (monitor_started)
    {
        if (set_monitor_state(2U, 0U) != RT_EOK)
        {
            monitor_transition_failed = RT_TRUE;
        }
        stop_ticks = read_monitor_cycles();
    }
    else
    {
        YDRASIL_SYSCTRL_CM_CTRL = 2U;
        stop_ticks = 0U;
    }
    monitor_started = RT_FALSE;

    if (benchmark_irq_locked)
    {
        benchmark_irq_locked = RT_FALSE;
        rt_hw_interrupt_enable(benchmark_irq_level);
    }
}

CORE_TICKS get_time(void)
{
    return stop_ticks;
}

secs_ret time_in_secs(CORE_TICKS ticks)
{
#if HAS_FLOAT
    return (secs_ret)ticks / (secs_ret)YDRASIL_CPU_FREQ_HZ;
#else
    return (secs_ret)(ticks / (CORE_TICKS)YDRASIL_CPU_FREQ_HZ);
#endif
}

int ydrasil_coremark_printf(const char *format, ...)
{
    static const char tick_format[] = "Total ticks      : %lu\n";
    static char buffer[256];
    va_list args;
    int length;

    if (rt_strcmp(format, tick_format) == 0)
    {
        length = snprintf(buffer, sizeof(buffer),
                          "Total ticks      : %llu\n",
                          (unsigned long long)get_time());
        rt_kputs(buffer);
        return length;
    }

    va_start(args, format);
    length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    rt_kputs(buffer);
    return length;
}

void portable_init(core_portable *port, int *argc, char *argv[])
{
    (void)argc;
    (void)argv;

    if (sizeof(ee_ptr_int) != sizeof(ee_u8 *))
    {
        ee_printf("ERROR! ee_ptr_int cannot hold a pointer.\n");
    }
    if (sizeof(ee_u32) != 4U)
    {
        ee_printf("ERROR! ee_u32 is not 32 bits.\n");
    }
    port->portable_id = 1;
}

void portable_fini(core_portable *port)
{
    port->portable_id = 0;
    if (monitor_transition_failed)
    {
        rt_kprintf("CoreMark monitor/LED transition timed out\n");
    }
}

void *portable_malloc(ee_size_t size)
{
    return rt_malloc(size);
}

void portable_free(void *pointer)
{
    rt_free(pointer);
}

static int parse_u32(const char *text, ee_u32 limit, ee_u32 *value)
{
    ee_u32 parsed = 0U;

    if (text == RT_NULL || *text == '\0')
    {
        return -RT_EINVAL;
    }
    while (*text != '\0')
    {
        ee_u32 digit;

        if (*text < '0' || *text > '9')
        {
            return -RT_EINVAL;
        }
        digit = (ee_u32)(*text - '0');
        if (parsed > (limit - digit) / 10U)
        {
            return -RT_EINVAL;
        }
        parsed = parsed * 10U + digit;
        text++;
    }
    *value = parsed;
    return RT_EOK;
}

static void set_team_id(const char *text)
{
    rt_size_t index = 0U;

    while (text[index] != '\0' && index < TEAM_ID_CAPACITY - 1U)
    {
        team_id[index] = text[index];
        index++;
    }
    team_id[index] = '\0';
}

static int console_getchar(void)
{
    rt_device_t console = rt_console_get_device();
    char character;

    if (console == RT_NULL)
    {
        extern char rt_hw_console_getchar(void);

        return (unsigned char)rt_hw_console_getchar();
    }

    while (rt_device_read(console, -1, &character, 1U) != 1U)
    {
        rt_thread_mdelay(1U);
    }
    return (unsigned char)character;
}

static void read_team_id(void)
{
    rt_size_t length = 0U;

    rt_kprintf("\nPlease enter your Team ID and press Enter:\n");
    rt_kprintf("team id: ");
    for (;;)
    {
        int character = console_getchar();

        if (character == '\r' || character == '\n')
        {
            rt_kprintf("\n");
            break;
        }
        if (character == '\b' || character == 127)
        {
            if (length != 0U)
            {
                length--;
                team_id[length] = '\0';
                rt_kprintf("\b \b");
            }
            continue;
        }
        if (character >= 32 && character <= 126 &&
            length < TEAM_ID_CAPACITY - 1U)
        {
            team_id[length++] = (char)character;
            team_id[length] = '\0';
            rt_kprintf("%c", character);
        }
    }

    if (length == 0U)
    {
        set_team_id(COREMARK_TEAM_ID);
    }
    rt_kprintf("Team ID locked: %s\n", team_id);
}

extern MAIN_RETURN_TYPE coremark_main(void);

static int coremark_command(int argc, char **argv)
{
    ee_u32 iterations = ITERATIONS;
    ee_u32 cycle_high;
    ee_u32 cycle_low;
    int display_result;
    int result;

    if (argc > 3 ||
        (argc >= 2 &&
         (parse_u32(argv[1], 0x7fffffffU, &iterations) != RT_EOK ||
          iterations == 0U)))
    {
        rt_kprintf("usage: coremark [iterations] [team-id]\n");
        rt_kprintf("default: %u iterations\n", (ee_u32)ITERATIONS);
        return -RT_EINVAL;
    }
    if ((YDRASIL_SYSCTRL_CM_STATUS & 1U) != 0U)
    {
        rt_kprintf("CoreMark monitor is already active\n");
        return -RT_EBUSY;
    }

    if (argc == 3)
    {
        set_team_id(argv[2]);
        rt_kprintf("Team ID locked: %s\n", team_id);
    }
    else
    {
        read_team_id();
    }

    display_result = sensor_display_wait_ready();
    if (display_result != YDRASIL_DRIVER_OK)
    {
        rt_kprintf("OLED is unavailable: %d\n", display_result);
    }

    seed4_volatile = (ee_s32)iterations;
    rt_kprintf("CoreMark Team ID: %s\n", team_id);
    rt_kprintf("CoreMark iterations: %u\n", iterations);
    rt_kprintf("CoreMark CPU frequency: %u Hz\n",
               (ee_u32)YDRASIL_CPU_FREQ_HZ);
    rt_kprintf("Starting CoreMark, please wait...\n");
    result = coremark_main();
    cycle_high = YDRASIL_SYSCTRL_CM_CYC_HI;
    cycle_low = YDRASIL_SYSCTRL_CM_CYC_LO;
    rt_kprintf("hardware monitor cycles: 0x%08x%08x\n",
               cycle_high, cycle_low);
    rt_kprintf("CoreMark Team ID: %s\n", team_id);
    return result;
}
MSH_CMD_EXPORT_ALIAS(coremark_command, coremark,
                     Run CoreMark with Team ID and hardware LED timing);

static int coremark_led_test_command(int argc, char **argv)
{
    ee_u32 duration_ms = COREMARK_LED_TEST_DEFAULT_MS;

    if (argc > 2 ||
        (argc == 2 &&
         (parse_u32(argv[1], 60000U, &duration_ms) != RT_EOK ||
          duration_ms == 0U)))
    {
        rt_kprintf("usage: coremark_led_test [milliseconds:1-60000]\n");
        return -RT_EINVAL;
    }
    if ((YDRASIL_SYSCTRL_CM_STATUS & 1U) != 0U)
    {
        rt_kprintf("CoreMark monitor is already active\n");
        return -RT_EBUSY;
    }
    if (set_monitor_state(1U, 1U) != RT_EOK)
    {
        rt_kprintf("CoreMark LED self-test: start timeout\n");
        return -RT_ETIMEOUT;
    }

    rt_kprintf("CoreMark LED self-test: ON for %u ms\n", duration_ms);
    rt_thread_mdelay(duration_ms);
    if (set_monitor_state(2U, 0U) != RT_EOK)
    {
        rt_kprintf("CoreMark LED self-test: stop timeout\n");
        return -RT_ETIMEOUT;
    }
    rt_kprintf("CoreMark LED self-test: PASS (LED OFF)\n");
    return RT_EOK;
}
MSH_CMD_EXPORT_ALIAS(coremark_led_test_command, coremark_led_test,
                     Exercise the hardware CoreMark LED hook);

int main(void)
{
#if YDRASIL_DISPLAY_STARTUP
    int display_result = sensor_display_startup();

    if (display_result != YDRASIL_DRIVER_OK)
    {
        rt_kprintf("OLED startup failed: %d\n", display_result);
    }
#endif
    rt_kprintf("Ydrasil RT-Thread 3.1.5 JYD CoreMark ready\n");
    rt_kprintf("commands: coremark [iterations] [team-id], ");
    rt_kprintf("coremark_led_test [ms], sensor, oled_test\n");
    return 0;
}
