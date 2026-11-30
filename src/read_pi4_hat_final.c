/*
 * Electrolytic tilt sensor reader – Rev 3 HAT firmware
 *
 * Hardware assumptions (Rev 3 schematic):
 *   - GPIO18 : single hardware PWM, exact 50 % -> AHCT125 1A -> LEFT
 *              RIGHT = NOT(LEFT) is generated on the board by U44 (1G04).
 *              GPIO19 is no longer a PWM output.
 *   - GPIO19 : LEFT_FB input = LEFT logic level through R63 (10 k).
 *              Kernel-timestamped rising/falling edges give the phase of
 *              every conversion; no GPIO level read, no 150 us deadline.
 *   - XOR edge detector (1G86) -> H5 jumper 1-2 -> ADS125H02 START
 *       => one conversion per LEFT edge (HIGH and LOW phase)
 *   - ADS125H02 MODE1.DELAY provides the settling wait (default 189 us)
 *   - GPIO24 : ADS125H02 DRDY# (dedicated pin 13), falling edge = data ready
 *   - GPIO22/23 : CS1# / CS2#  (CS2 = MODE4 register on the HV side)
 *   - RESET# : 10 k pull-up on board (no GPIO) -> RESET command only
 *   - EXC_EN watchdog (1G123, 100 ms) is pure hardware: if LEFT stops
 *     toggling for any reason both excitation outputs go Hi-Z.
 *
 * Timing budget per half period (T/2 = 500 us at 1 kHz):
 *   edge +0        START (XOR pulse ~10 us)
 *   edge +DELAY    conversion window starts
 *   edge +DELAY+~129  DRDY# falls (ADS_CONV_US measured at 40 kSPS, sinc5)
 *   next DRDY      data register is overwritten -> RDATA deadline
 *
 * Changes from Rev 2 firmware:
 *   - PWM channel 2 / POLA2 / GPIO19 ALT5 removed; DUTY = exact 50 %
 *   - Phase tag = direction of the last LEFT_FB edge before the DRDY timestamp
 *   - Excitation frequency is a runtime parameter (argv[2])
 *   - Channel switch commits selected_channel only after MODE4 verified
 *   - stdout CSV, stderr stats, TCP server and temperature read moved to a
 *     non-realtime I/O thread
 *   - Start-up environment checks, periodic PWM register self-check
 *   - Dropped kernel events are counted via line_seqno
 *
 * Review fixes (this revision):
 *   1. ADC stall detection (consecutive DRDY timeouts / tag failures) with
 *      automatic configuration restore; TCP answers STALE when no valid
 *      report has been published for tm.stale_us
 *   2. After a failed channel switch the MUX state is treated as unknown:
 *      nothing is accumulated until the full configuration is verified again
 *   3. drdy_drain() keeps drdy_seqno_last in step (no false drdy_drop counts)
 *   4. TCP #deg? / #vol? return the LPF (+fit +offset) values again
 *   5. report_lock uses priority inheritance
 *   6. The acquisition loop no longer writes to stderr: messages go through
 *      a lock-free ring and are printed by the I/O thread
 *   7. Late-read check also uses a time deadline; RT priority 40 (below the
 *      kernel IRQ threads at 50)
 *   8. Device-tree checks resolve the node through __symbols__; a missing
 *      node is reported instead of silently passing
 *   9. ADC start-up messages go to stderr (stdout is CSV only)
 *  10. A fault exit returns EXIT_FAILURE
 *  11. SIGPIPE ignored, SIGHUP handled; arguments validated; poll errors
 *      on the GPIO event fds are fatal instead of spinning
 */

#define _GNU_SOURCE
#define _FILE_OFFSET_BITS 64

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

/* ------------------------------------------------------------------ */
/* Build-time configuration                                            */
/* ------------------------------------------------------------------ */

/*
 * Reference selection (ADS125H02 REF register, address 06h)
 *   0 : AVDD/AGND  -> ratiometric with the 5 V excitation rail (default)
 *   1 : REFP0/REFN0 -> REF5040 4.096 V absolute reference
 */
#ifndef USE_REF5040
#define USE_REF5040 0
#endif

/*
 * PGA gain code (MODE4 GAIN[3:0]): 0x04 = 1, 0x05 = 2, 0x06 = 4 ...
 * Full scale = +/-VREF/gain (ratiometric: +/-5 V at gain 1, +/-2.5 V at gain 2).
 * Sensor: 400 uV/mdeg, +/-3 deg linear -> +/-1.2 V VDIFF peak, so gain 2 is
 * the highest that fits with margin. Gain 1 is the safe default.
 */
#ifndef ADS_GAIN_CODE
#define ADS_GAIN_CODE   0x04U
#define ADS_GAIN_NUM    1LL
#define ADS_GAIN_DEN    1LL
#endif
#if !defined(ADS_GAIN_NUM) || !defined(ADS_GAIN_DEN)
#error "ADS_GAIN_CODE overridden: define ADS_GAIN_NUM and ADS_GAIN_DEN as well"
#endif

/*
 * MODE1.DELAY[3:0] – settling delay inserted by the ADC after the START edge.
 * Codes 0..7 = 0, 50, 59, 67, 85, 119, 189, 328 us. 0x06 (189 us) is the
 * default; timing_init() refuses combinations that do not fit the half period.
 */
#ifndef ADS_DELAY_CODE
#define ADS_DELAY_CODE  0x06U
#endif

/* ------------------------------------------------------------------ */

#define GPIO_CHIP          "/dev/gpiochip0"
#define GPIO_PWM_LEFT      18U
#define GPIO_LEFT_FB       19U
#define GPIO_ADC_CS1       22U
#define GPIO_ADC_CS2       23U
#define GPIO_ADC_DRDY      24U

#define SPI_DEVICE         "/dev/spidev0.0"
#define SPI_SPEED_HZ       8000000U

#define DEFAULT_TCP_PORT       5005U
#define DEFAULT_FREQ_HZ        1000U
#define FREQ_MIN_HZ              50U   /* HW watchdog (100 ms) needs edges well inside 100 ms */
#define FREQ_MAX_HZ            2000U   /* ADC budget rejects most of this range anyway */

#define ADS_CONV_US             129U   /* conversion time incl. overhead, 40 kSPS sinc5 (measured) */
#define DT_MIN_SLACK_US          60U   /* DRDY cannot come earlier than DELAY + this */
#define RDATA_MARGIN_US          40U   /* DRDY / RDATA must finish this far before the deadline */

#define RT_PRIORITY              40    /* below the kernel IRQ threads (SCHED_FIFO 50) */
#define IO_THREAD_STACK_BYTES (256U * 1024U)

#define POLL_PERIOD_MS            3
#define EDGE_RING_SIZE           16U
#define DRDY_EVENT_BUFFER        64U
#define EDGE_EVENT_BUFFER       128U
#define SELFCHECK_PERIOD_US   50000ULL
#define SWITCH_RETRY_BACKOFF_US 20000ULL
#define IO_TICK_US            20000ULL
#define REPORT_INTERVAL_US   100000ULL
#define LPF_TAU_SECONDS       5.0
#define ROBUST_MAX_PAIRS       512U
#define ROBUST_MAD_K           6.0
#define ROBUST_MIN_THRESHOLD   8.0
#define CHANNEL_BATCH_PAIRS     50U
#define MUX_SETTLE_PAIRS         1U   /* pairs discarded right after a MUX change */
#define MUX_WRITE_RETRIES        3U
#define WARMUP_PAIRS            20U

/* ADC health supervision */
#define ADC_STALL_TIMEOUTS              10U        /* consecutive DRDY timeout periods */
#define ADC_STALL_TAG_FAILS             50U        /* consecutive phase-tag failures */
#define ADC_RESTORE_MIN_INTERVAL_US 500000ULL      /* at most one stall restore per 0.5 s */
#define ADC_RETRY_BACKOFF_US        100000ULL      /* after a failed restore */
#define ADS_RESET_SETTLE_US           1000U
#define STALE_MIN_US               1000000ULL      /* TCP answers STALE after this (or 5 cycles) */

/* Deferred log ring (acquisition thread -> I/O thread) */
#define LOG_RING_SIZE           64U
#define LOG_MSG_LEN            200U

#define TCP_MAX_CLIENTS        8
#define TCP_RX_BUFFER_SIZE    128

/* Raspberry Pi 4 / BCM2711 peripheral addresses. */
#define GPIO_BASE_PHYS     0xFE200000UL
#define PWM_BASE_PHYS      0xFE20C000UL
#define CLK_BASE_PHYS      0xFE101000UL
#define PERIPHERAL_SIZE    4096UL

#define GPFSEL1            1U
#define GPFSEL1_GPIO18_MASK (7U << 24)
#define GPFSEL1_GPIO18_ALT5 (2U << 24)
#define PWM_CTL            0U
#define PWM_STA            1U
#define PWM_RNG1           4U
#define PWM_DAT1           5U
#define CM_PWMCTL          (0xA0U / 4U)
#define CM_PWMDIV          (0xA4U / 4U)

#define CM_PASSWORD        0x5A000000U
#define CM_CTL_SRC_OSC     0x00000001U
#define CM_CTL_ENAB        0x00000010U
#define CM_CTL_KILL        0x00000020U
#define CM_CTL_BUSY        0x00000080U

#define PWM_CTL_PWEN1      (1U << 0)
#define PWM_CTL_MSEN1      (1U << 7)
#define PWM_CTL_EXPECT     (PWM_CTL_PWEN1 | PWM_CTL_MSEN1)

/* 54 MHz oscillator / 2 = 27 MHz PWM clock; range = 27 MHz / f. */
#define PWM_CLOCK_DIVIDER   2U
#define PWM_CLOCK_HZ        27000000U

/* ADS125H02 commands / registers */
#define ADS_CMD_RESET      0x06U
#define ADS_CMD_RDATA      0x12U
#define ADS_CMD_RREG       0x20U
#define ADS_CMD_WREG       0x40U

#define ADS_REG_ID         0x00U
#define ADS_REG_STATUS0    0x01U
#define ADS_REG_MODE0      0x02U
#define ADS_REG_MODE1      0x03U
#define ADS_REG_MODE3      0x05U
#define ADS_REG_REF        0x06U
#define ADS_REG_MODE4      0x10U   /* CS2 */

#define ADS_MODE0_40000SPS          0x80U
#define ADS_MODE1_PULSE             0x10U
#define ADS_MODE1_VALUE             (ADS_MODE1_PULSE | (ADS_DELAY_CODE & 0x0FU))
#define ADS_MODE3_STATUS_OFF        0x00U
#define ADS_MODE4_MUX_AIN1_AINCOM   0x20U
#define ADS_MODE4_MUX_AIN0_AINCOM   0x30U

#define ADS_REF_AVDD_AGND           0x05U
#define ADS_REF_REFP0_REFN0         0x0AU

#if USE_REF5040
#define ADS_REF_VALUE   ADS_REF_REFP0_REFN0
#define ADS_VREF_UV     4096000LL
#else
#define ADS_REF_VALUE   ADS_REF_AVDD_AGND
#define ADS_VREF_UV     5000000LL
#endif

#define ADS_CODE_FS        8388608LL

/* 1 degree = 400 mV = 400 uV/mdeg */
#define SENSOR_UV_PER_MDEG 400.0

#define DT_ROOT            "/proc/device-tree"

/* Final angle offset correction [mdeg]. */
static double offset_ch1 = 0.0;
static double offset_ch2 = 0.0;

/* ------------------------------------------------------------------ */
/* Types                                                               */
/* ------------------------------------------------------------------ */

struct gpio_group {
    int fd;
    unsigned int count;
};

struct channel_state {
    int64_t high_sum;
    int64_t low_sum;
    int64_t vdiff_sum;
    uint32_t sample_count;

    int32_t high_buf[ROBUST_MAX_PAIRS];
    int32_t low_buf[ROBUST_MAX_PAIRS];
    uint32_t pair_count;

    uint32_t spike_edge_count;
    uint32_t spike_reject_count;
    uint32_t spike_fallback_count;
};

/* Runtime timing, derived from the excitation frequency. */
struct timing {
    unsigned int freq_hz;
    uint32_t pwm_range;
    uint32_t pwm_duty;
    uint64_t half_us;          /* half period */
    uint64_t pair_min_us;      /* LOW DRDY must follow HIGH DRDY by ~half period */
    uint64_t pair_max_us;
    uint64_t dt_min_us;        /* accepted DRDY - edge distance */
    uint64_t dt_max_us;
    uint64_t drdy_timeout_us;
    uint64_t stale_us;         /* no report for this long -> TCP answers STALE */
};

struct edge {
    uint64_t ts_us;
    int high;                  /* rising edge = HIGH phase starts */
};

/* Everything the I/O thread needs for one report line. */
struct report_snapshot {
    uint64_t seq;
    uint64_t publish_us;                   /* CLOCK_MONOTONIC at publication */
    double elapsed_s;
    int64_t ch1_high, ch1_low, ch2_high, ch2_low;
    int32_t ch1_uv, ch2_uv;
    double ch1_mdeg, ch2_mdeg;             /* raw, this report only */
    double ch1_lpf_uv, ch2_lpf_uv;         /* LPF output [uV] */
    double ch1_lpf_mdeg, ch2_lpf_mdeg;     /* LPF + 5th-order fit */
    uint32_t ch1_count, ch2_count;
    uint32_t ch1_accepted, ch2_accepted;
    uint32_t ch1_spike_edge, ch1_spike_reject, ch1_spike_fallback;
    uint32_t ch2_spike_edge, ch2_spike_reject, ch2_spike_fallback;
    uint64_t missed, drdy_timeout, tag_fail, late_read, rdata_fail, unpaired;
    uint64_t mux_retry, mux_reset, switch_fail, edge_dropped, drdy_dropped;
    uint64_t adc_stall, adc_restore, adc_restore_fail;
};

struct tcp_client {
    int fd;
    char rx[TCP_RX_BUFFER_SIZE];
    size_t used;
};

struct io_state {
    int server_fd;
    struct tcp_client clients[TCP_MAX_CLIENTS];
};

/* ------------------------------------------------------------------ */
/* Globals                                                             */
/* ------------------------------------------------------------------ */

static volatile sig_atomic_t running = 1;

static struct timing tm;

static int spi_fd = -1;
static struct gpio_group chip_select = {-1, 0};
static struct gpio_group drdy = {-1, 0};
static struct gpio_group leftfb = {-1, 0};
static volatile uint32_t *gpio_regs;
static volatile uint32_t *pwm_regs;
static volatile uint32_t *clk_regs;
static uint32_t saved_gpfsel1;
static int pwm_gpio_configured;

static struct edge edge_ring[EDGE_RING_SIZE];
static unsigned int edge_head;
static unsigned int edge_count;
static uint32_t edge_seqno_last;
static uint32_t drdy_seqno_last;

static pthread_mutex_t report_lock;
static struct report_snapshot report_shared;

/* diagnostics (acquisition thread only; published through the snapshot) */
static uint64_t dbg_drdy_timeout = 0;
static uint64_t dbg_tag_fail = 0;
static uint64_t dbg_late_read = 0;
static uint64_t dbg_rdata_fail = 0;
static uint64_t dbg_unpaired = 0;
static uint64_t dbg_mux_retry = 0;
static uint64_t dbg_mux_reset_fallback = 0;
static uint64_t dbg_switch_fail = 0;
static uint64_t dbg_edge_dropped = 0;
static uint64_t dbg_drdy_dropped = 0;
static uint64_t dbg_pairs_ok = 0;
static uint64_t dbg_adc_stall = 0;
static uint64_t dbg_adc_restore = 0;
static uint64_t dbg_adc_restore_fail = 0;

/* ADC health state (acquisition thread only) */
static int adc_unknown;                 /* configuration / MUX not verified */
static uint64_t adc_retry_at;           /* earliest time for the next restore */
static uint64_t adc_last_restore_us;
static unsigned int stall_timeouts;
static unsigned int stall_tag_fails;

static const unsigned int ads_delay_us[8] = { 0, 50, 59, 67, 85, 119, 189, 328 };

static void on_signal(int signo)
{
    (void)signo;
    running = 0;
}

static uint64_t monotonic_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static void peripheral_barrier(void)
{
    __sync_synchronize();
}

/* ------------------------------------------------------------------ */
/* Deferred logging: the acquisition thread never writes to stderr     */
/* ------------------------------------------------------------------ */

static char log_ring[LOG_RING_SIZE][LOG_MSG_LEN];
static unsigned int log_head;       /* written by the acquisition thread */
static unsigned int log_tail;       /* written by the I/O thread */
static unsigned int log_lost;
static int log_deferred;            /* main thread only: 0 = print directly */

static void rt_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/*
 * Single producer (main / acquisition thread). Before the I/O thread runs
 * (start-up) and after it is joined (shutdown) messages go straight to
 * stderr; in between they are queued and printed by the I/O thread.
 */
static void rt_log(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);

    if (!log_deferred) {
        vfprintf(stderr, fmt, ap);
        va_end(ap);
        return;
    }

    unsigned int head = log_head;
    unsigned int next = (head + 1U) % LOG_RING_SIZE;
    if (next == __atomic_load_n(&log_tail, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add(&log_lost, 1U, __ATOMIC_RELAXED);
    } else {
        vsnprintf(log_ring[head], LOG_MSG_LEN, fmt, ap);
        __atomic_store_n(&log_head, next, __ATOMIC_RELEASE);
    }
    va_end(ap);
}

/* Single consumer (I/O thread, or main after the join). */
static void log_drain(void)
{
    unsigned int tail = log_tail;
    while (tail != __atomic_load_n(&log_head, __ATOMIC_ACQUIRE)) {
        fputs(log_ring[tail], stderr);
        tail = (tail + 1U) % LOG_RING_SIZE;
        __atomic_store_n(&log_tail, tail, __ATOMIC_RELEASE);
    }
    unsigned int lost = __atomic_exchange_n(&log_lost, 0U, __ATOMIC_RELAXED);
    if (lost != 0U)
        fprintf(stderr, "[log] %u messages dropped (ring full)\n", lost);
}

/* ------------------------------------------------------------------ */
/* Timing derivation                                                   */
/* ------------------------------------------------------------------ */

static int timing_init(unsigned int freq_hz, unsigned int delay_code)
{
    if (freq_hz < FREQ_MIN_HZ || freq_hz > FREQ_MAX_HZ) {
        fprintf(stderr, "frequency %u Hz out of range (%u..%u)\n",
                freq_hz, FREQ_MIN_HZ, FREQ_MAX_HZ);
        return -1;
    }
    if (delay_code >= 8U) {
        fprintf(stderr, "ADS_DELAY_CODE 0x%X is longer than any usable half period\n", delay_code);
        return -1;
    }
    if ((PWM_CLOCK_HZ % freq_hz) != 0U) {
        fprintf(stderr, "%u Hz: 27 MHz / f is not an integer PWM range\n", freq_hz);
        return -1;
    }
    uint32_t range = PWM_CLOCK_HZ / freq_hz;
    if (range & 1U) {
        fprintf(stderr, "%u Hz: PWM range %u is odd, exact 50 %% impossible\n", freq_hz, range);
        return -1;
    }

    tm.freq_hz = freq_hz;
    tm.pwm_range = range;
    tm.pwm_duty = range / 2U;
    tm.half_us = (uint64_t)(500000.0 / (double)freq_hz + 0.5);

    unsigned int delay = ads_delay_us[delay_code];
    uint64_t dt_expected = (uint64_t)delay + ADS_CONV_US;
    if (dt_expected + RDATA_MARGIN_US > tm.half_us) {
        fprintf(stderr,
                "DELAY %u us + conversion %u us + margin %u us does not fit the %llu us "
                "half period at %u Hz; lower ADS_DELAY_CODE or the frequency\n",
                delay, ADS_CONV_US, RDATA_MARGIN_US,
                (unsigned long long)tm.half_us, freq_hz);
        return -1;
    }

    tm.dt_min_us = (uint64_t)delay + DT_MIN_SLACK_US;
    tm.dt_max_us = tm.half_us - 10U;
    tm.pair_min_us = tm.half_us * 8U / 10U;
    tm.pair_max_us = tm.half_us * 12U / 10U;
    tm.drdy_timeout_us = tm.half_us * 6U;
    if (tm.drdy_timeout_us < 3000ULL)
        tm.drdy_timeout_us = 3000ULL;

    /* One CH1+CH2 cycle; a report older than 5 cycles (min 1 s) is stale. */
    uint64_t cycle_us = 2ULL * (CHANNEL_BATCH_PAIRS + MUX_SETTLE_PAIRS) * 2ULL * tm.half_us;
    tm.stale_us = cycle_us * 5ULL;
    if (tm.stale_us < STALE_MIN_US)
        tm.stale_us = STALE_MIN_US;
    return 0;
}

/* ------------------------------------------------------------------ */
/* Hardware PWM – GPIO18 only                                          */
/* ------------------------------------------------------------------ */

static void *map_peripheral(int mem_fd, off_t address)
{
    void *mapped = mmap(NULL, PERIPHERAL_SIZE, PROT_READ | PROT_WRITE,
                        MAP_SHARED, mem_fd, address);
    if (mapped == MAP_FAILED) {
        perror("mmap");
        return NULL;
    }
    return mapped;
}

static int wait_pwm_clock(int expected_busy)
{
    for (unsigned int i = 0; i < 1000000U; ++i) {
        int busy = (clk_regs[CM_PWMCTL] & CM_CTL_BUSY) != 0;
        if (busy == expected_busy)
            return 0;
    }
    return -1;
}

static int start_hardware_pwm(uint64_t *epoch_us)
{
    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (mem_fd < 0) {
        perror("/dev/mem (run as root)");
        return -1;
    }

    gpio_regs = map_peripheral(mem_fd, GPIO_BASE_PHYS);
    pwm_regs = map_peripheral(mem_fd, PWM_BASE_PHYS);
    clk_regs = map_peripheral(mem_fd, CLK_BASE_PHYS);
    close(mem_fd);

    if (gpio_regs == NULL || pwm_regs == NULL || clk_regs == NULL)
        return -1;

    /* Only GPIO18 is touched. GPIO19 (LEFT_FB) belongs to the kernel. */
    saved_gpfsel1 = gpio_regs[GPFSEL1];
    uint32_t fsel = saved_gpfsel1;
    fsel &= ~GPFSEL1_GPIO18_MASK;
    fsel |= GPFSEL1_GPIO18_ALT5;
    gpio_regs[GPFSEL1] = fsel;
    peripheral_barrier();
    pwm_gpio_configured = 1;

    pwm_regs[PWM_CTL] = 0;
    clk_regs[CM_PWMCTL] = CM_PASSWORD | CM_CTL_KILL;
    peripheral_barrier();

    if (wait_pwm_clock(0) < 0) {
        fprintf(stderr, "PWM clock did not stop\n");
        return -1;
    }

    clk_regs[CM_PWMDIV] = CM_PASSWORD | (PWM_CLOCK_DIVIDER << 12);
    clk_regs[CM_PWMCTL] = CM_PASSWORD | CM_CTL_SRC_OSC | CM_CTL_ENAB;
    peripheral_barrier();

    if (wait_pwm_clock(1) < 0) {
        fprintf(stderr, "PWM clock did not start\n");
        return -1;
    }

    pwm_regs[PWM_STA] = 0x01FCU;
    pwm_regs[PWM_RNG1] = tm.pwm_range;
    usleep(10);
    pwm_regs[PWM_DAT1] = tm.pwm_duty;
    peripheral_barrier();

    pwm_regs[PWM_CTL] = PWM_CTL_EXPECT;
    peripheral_barrier();

    *epoch_us = monotonic_us();
    return 0;
}

static void stop_hardware_pwm(void)
{
    if (pwm_regs != NULL) {
        pwm_regs[PWM_CTL] = 0;      /* output low -> HW watchdog takes both to Hi-Z after 100 ms */
        peripheral_barrier();
    }
    if (gpio_regs != NULL && pwm_gpio_configured) {
        uint32_t fsel = gpio_regs[GPFSEL1];
        fsel = (fsel & ~GPFSEL1_GPIO18_MASK) | (saved_gpfsel1 & GPFSEL1_GPIO18_MASK);
        gpio_regs[GPFSEL1] = fsel;
        peripheral_barrier();
    }
    if (gpio_regs != NULL)
        munmap((void *)gpio_regs, PERIPHERAL_SIZE);
    if (pwm_regs != NULL)
        munmap((void *)pwm_regs, PERIPHERAL_SIZE);
    if (clk_regs != NULL)
        munmap((void *)clk_regs, PERIPHERAL_SIZE);

    gpio_regs = NULL;
    pwm_regs = NULL;
    clk_regs = NULL;
    pwm_gpio_configured = 0;
}

/*
 * Periodic self-check: the PWM setup must not change underneath us
 * (audio driver, kernel PWM driver, another process poking registers).
 */
static int excitation_ok(void)
{
    uint32_t ctl  = pwm_regs[PWM_CTL] & 0xFFFFU;
    uint32_t fsel = gpio_regs[GPFSEL1] & GPFSEL1_GPIO18_MASK;
    uint32_t cm   = clk_regs[CM_PWMCTL] & 0x1FU;          /* SRC + ENAB, BUSY excluded */
    uint32_t div  = (clk_regs[CM_PWMDIV] >> 12) & 0xFFFU;

    return ctl == PWM_CTL_EXPECT && fsel == GPFSEL1_GPIO18_ALT5 &&
           cm == (CM_CTL_SRC_OSC | CM_CTL_ENAB) && div == PWM_CLOCK_DIVIDER &&
           pwm_regs[PWM_RNG1] == tm.pwm_range && pwm_regs[PWM_DAT1] == tm.pwm_duty;
}

/* ------------------------------------------------------------------ */
/* Start-up environment checks                                         */
/* ------------------------------------------------------------------ */

/* 1 = node exists and is enabled, 0 = disabled, -1 = node not found. */
static int dt_node_enabled(const char *node_path)
{
    char path[320];
    char buffer[16] = {0};

    snprintf(path, sizeof(path), DT_ROOT "%s", node_path);
    if (access(path, F_OK) != 0)
        return -1;

    snprintf(path, sizeof(path), DT_ROOT "%s/status", node_path);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return 1;                   /* no status property = enabled */
    ssize_t n = read(fd, buffer, sizeof(buffer) - 1U);
    close(fd);
    return n > 0 && strncmp(buffer, "ok", 2) == 0;
}

/*
 * Resolve a device-tree label through __symbols__ (the node path differs
 * between kernel versions), fall back to a fixed path.
 */
static int dt_symbol_enabled(const char *symbol, const char *fallback_node)
{
    char path[128];
    char node[256] = {0};

    snprintf(path, sizeof(path), DT_ROOT "/__symbols__/%s", symbol);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        ssize_t n = read(fd, node, sizeof(node) - 1U);
        close(fd);
        if (n > 0 && node[0] == '/') {
            int rc = dt_node_enabled(node);
            if (rc >= 0)
                return rc;
        }
    }
    return dt_node_enabled(fallback_node);
}

static int cmdline_contains(const char *needle)
{
    char buffer[2048] = {0};
    int fd = open("/proc/cmdline", O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return 0;
    ssize_t n = read(fd, buffer, sizeof(buffer) - 1U);
    close(fd);
    return n > 0 && strstr(buffer, needle) != NULL;
}

static int check_environment(void)
{
    int pwm = dt_symbol_enabled("pwm", "/soc/pwm@7e20c000");
    if (pwm > 0) {
        fprintf(stderr, "refusing to start: the kernel PWM driver is enabled "
                        "(dtoverlay=pwm*) and would fight over the PWM block\n");
        return -1;
    }

    int audio = dt_symbol_enabled("audio", "/soc/audio");
    if (audio > 0) {
        fprintf(stderr, "refusing to start: dtparam=audio=on - the audio driver "
                        "reprograms the PWM clock. Set dtparam=audio=off in config.txt\n");
        return -1;
    }
    if (audio < 0)
        fprintf(stderr, "note: audio device-tree node not found; the audio check could "
                        "not be done, relying on the runtime PWM self-check\n");

    /* Newer kernels switch the headphone jack through the command line. */
    if (cmdline_contains("snd_bcm2835.enable_headphones=1"))
        fprintf(stderr, "warning: headphone audio is enabled on the kernel command line; "
                        "playing audio will reprogram the PWM clock and stop this program\n");
    return 0;
}

/* ------------------------------------------------------------------ */
/* GPIO (character device v2)                                          */
/* ------------------------------------------------------------------ */

static int gpio_line_used(int chip_fd, unsigned int offset)
{
    struct gpio_v2_line_info info;
    memset(&info, 0, sizeof(info));
    info.offset = offset;
    if (ioctl(chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, &info) < 0)
        return -1;
    return (info.flags & GPIO_V2_LINE_FLAG_USED) != 0ULL;
}

static int gpio_request(int chip_fd, const unsigned int *offsets,
                        unsigned int count, uint64_t flags,
                        uint64_t initial_bits, unsigned int event_buffer,
                        const char *consumer, struct gpio_group *group)
{
    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));

    for (unsigned int i = 0; i < count; ++i)
        req.offsets[i] = offsets[i];

    req.num_lines = count;
    req.config.flags = flags;
    req.event_buffer_size = event_buffer;
    snprintf(req.consumer, sizeof(req.consumer), "%s", consumer);

    if (flags & GPIO_V2_LINE_FLAG_OUTPUT) {
        req.config.num_attrs = 1;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = initial_bits;
        req.config.attrs[0].mask = (1ULL << count) - 1ULL;
    }

    if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
        perror("GPIO_V2_GET_LINE_IOCTL");
        return -1;
    }

    group->fd = req.fd;
    group->count = count;
    return 0;
}

static int gpio_set(const struct gpio_group *group, uint64_t bits)
{
    struct gpio_v2_line_values values = {
        .bits = bits,
        .mask = (1ULL << group->count) - 1ULL
    };
    return ioctl(group->fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &values);
}

static int select_cs(unsigned int cs)
{
    return gpio_set(&chip_select, cs == 1U ? 0x2ULL : 0x1ULL);
}

static void deselect_cs(void)
{
    (void)gpio_set(&chip_select, 0x3ULL);
}

/*
 * Drop any queued DRDY events (used at start, after a MUX change and after
 * a restore). drdy.fd is O_NONBLOCK. The sequence number is kept in step so
 * that deliberately discarded events are not counted as kernel drops.
 */
static void drdy_drain(void)
{
    struct gpio_v2_line_event ev;
    while (read(drdy.fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev))
        drdy_seqno_last = ev.line_seqno;
}

/* ------------------------------------------------------------------ */
/* LEFT_FB edge ring and phase tagging                                 */
/* ------------------------------------------------------------------ */

/* leftfb.fd is O_NONBLOCK: pull every queued edge into the ring. */
static void edge_drain(void)
{
    struct gpio_v2_line_event ev;
    for (;;) {
        ssize_t n = read(leftfb.fd, &ev, sizeof(ev));
        if (n != (ssize_t)sizeof(ev))
            break;
        if (edge_seqno_last != 0U && ev.line_seqno != edge_seqno_last + 1U)
            dbg_edge_dropped += (uint64_t)(ev.line_seqno - edge_seqno_last - 1U);
        edge_seqno_last = ev.line_seqno;

        edge_ring[edge_head].ts_us = ev.timestamp_ns / 1000ULL;
        edge_ring[edge_head].high = (ev.id == GPIO_V2_LINE_EVENT_RISING_EDGE);
        edge_head = (edge_head + 1U) % EDGE_RING_SIZE;
        if (edge_count < EDGE_RING_SIZE)
            edge_count++;
    }
}

static const struct edge *latest_edge_before(uint64_t ts_us)
{
    for (unsigned int i = 0; i < edge_count; ++i) {
        unsigned int idx = (edge_head + EDGE_RING_SIZE - 1U - i) % EDGE_RING_SIZE;
        if (edge_ring[idx].ts_us < ts_us)
            return &edge_ring[idx];
    }
    return NULL;
}

/*
 * The phase of a conversion is the direction of the last LEFT edge before
 * its DRDY. DRDY - edge must sit in the expected window (DELAY + conversion),
 * otherwise an edge was lost or the ADC is not following START -> discard.
 */
static int tag_phase(uint64_t drdy_us, int *high)
{
    const struct edge *e = latest_edge_before(drdy_us);
    if (e == NULL)
        return -1;
    uint64_t dt = drdy_us - e->ts_us;
    if (dt < tm.dt_min_us || dt > tm.dt_max_us)
        return -1;
    *high = e->high;
    return 0;
}

/*
 * Wait for events on LEFT_FB and DRDY.
 * Returns 1 with the DRDY timestamp, 0 when only edges arrived or the poll
 * was interrupted, -1 on poll timeout, -2 on a fatal fd error.
 */
static int wait_events(uint64_t *drdy_us)
{
    struct pollfd pfd[2] = {
        { .fd = leftfb.fd, .events = POLLIN, .revents = 0 },
        { .fd = drdy.fd,   .events = POLLIN, .revents = 0 },
    };
    int rc = poll(pfd, 2, POLL_PERIOD_MS);
    if (rc < 0)
        return errno == EINTR ? 0 : -2;
    if (rc == 0)
        return -1;
    if ((pfd[0].revents | pfd[1].revents) & (POLLERR | POLLHUP | POLLNVAL))
        return -2;

    if (pfd[0].revents & POLLIN)
        edge_drain();
    if (!(pfd[1].revents & POLLIN))
        return 0;

    struct gpio_v2_line_event ev;
    if (read(drdy.fd, &ev, sizeof(ev)) != (ssize_t)sizeof(ev))
        return 0;
    edge_drain();   /* the matching edge is older than this DRDY; make sure it is in the ring */

    if (drdy_seqno_last != 0U && ev.line_seqno != drdy_seqno_last + 1U)
        dbg_drdy_dropped += (uint64_t)(ev.line_seqno - drdy_seqno_last - 1U);
    drdy_seqno_last = ev.line_seqno;

    *drdy_us = ev.timestamp_ns / 1000ULL;
    return 1;
}

/* A newer DRDY is already queued -> the data register has been overwritten. */
static int drdy_pending(void)
{
    struct pollfd pfd = { .fd = drdy.fd, .events = POLLIN, .revents = 0 };
    return poll(&pfd, 1, 0) > 0;
}

/* ------------------------------------------------------------------ */
/* ADS125H02 SPI                                                       */
/* ------------------------------------------------------------------ */

static uint8_t ads_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (unsigned int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
    }
    return crc;
}

static int spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    struct spi_ioc_transfer tr;
    memset(&tr, 0, sizeof(tr));
    tr.tx_buf = (uintptr_t)tx;
    tr.rx_buf = (uintptr_t)rx;
    tr.len = (uint32_t)len;
    tr.speed_hz = SPI_SPEED_HZ;
    tr.bits_per_word = 8;
    return ioctl(spi_fd, SPI_IOC_MESSAGE(1), &tr) < 0 ? -1 : 0;
}

static int ads_transaction(unsigned int cs, const uint8_t *tx,
                           uint8_t *rx, size_t len)
{
    if (select_cs(cs) < 0)
        return -1;
    int rc = spi_transfer(tx, rx, len);
    deselect_cs();
    return rc;
}

static int ads_command(uint8_t command)
{
    uint8_t tx[4] = {command, 0, 0, 0};
    uint8_t rx[4] = {0};
    tx[2] = ads_crc8(tx, 2);
    if (ads_transaction(1, tx, rx, sizeof(tx)) < 0)
        return -1;
    return rx[3] == tx[2] ? 0 : -1;
}

static int ads_read_reg(uint8_t address, uint8_t *value)
{
    uint8_t tx[6] = {0};
    uint8_t rx[6] = {0};
    tx[0] = ADS_CMD_RREG | (address & 0x1FU);
    tx[2] = ads_crc8(tx, 2);
    unsigned int cs = address >= 0x10U ? 2U : 1U;

    if (ads_transaction(cs, tx, rx, sizeof(tx)) < 0)
        return -1;
    if (rx[3] != tx[2])
        return -1;
    if (rx[5] != ads_crc8(&rx[4], 1))
        return -1;
    *value = rx[4];
    return 0;
}

static int ads_write_reg(uint8_t address, uint8_t value)
{
    uint8_t tx[4] = { ADS_CMD_WREG | (address & 0x1FU), value, 0, 0 };
    uint8_t rx[4] = {0};
    tx[2] = ads_crc8(tx, 2);
    unsigned int cs = address >= 0x10U ? 2U : 1U;

    if (ads_transaction(cs, tx, rx, sizeof(tx)) < 0)
        return -1;
    return rx[3] == tx[2] ? 0 : -1;
}

static int ads_write_verify(uint8_t address, uint8_t value, const char *name)
{
    uint8_t rb = 0;
    if (ads_write_reg(address, value) < 0) {
        rt_log("ADS %s write failed\n", name);
        return -1;
    }
    if (ads_read_reg(address, &rb) < 0 || rb != value) {
        rt_log("ADS %s verify failed (expected=0x%02X actual=0x%02X)\n",
               name, value, rb);
        return -1;
    }
    return 0;
}

static int ads_read_data(int32_t *code)
{
    uint8_t tx[8] = { ADS_CMD_RDATA, 0, 0, 0, 0, 0, 0, 0 };
    uint8_t rx[8] = {0};
    tx[2] = ads_crc8(tx, 2);

    if (ads_transaction(1, tx, rx, sizeof(tx)) < 0)
        return -1;
    if (rx[3] != tx[2])
        return -1;
    if (rx[7] != ads_crc8(&rx[4], 3))
        return -1;

    uint32_t raw = ((uint32_t)rx[4] << 16) | ((uint32_t)rx[5] << 8) | rx[6];
    if (raw & 0x800000UL)
        raw |= 0xFF000000UL;
    *code = (int32_t)raw;
    return 0;
}

static uint8_t mux_for_channel(unsigned int channel)
{
    return channel == 0U ? ADS_MODE4_MUX_AIN0_AINCOM : ADS_MODE4_MUX_AIN1_AINCOM;
}

static int ads_configure(unsigned int channel)
{
    if (ads_write_verify(ADS_REG_MODE3, ADS_MODE3_STATUS_OFF, "MODE3") < 0) return -1;
    if (ads_write_verify(ADS_REG_MODE0, ADS_MODE0_40000SPS, "MODE0") < 0)  return -1;
    if (ads_write_verify(ADS_REG_MODE1, ADS_MODE1_VALUE, "MODE1") < 0)     return -1;
    if (ads_write_verify(ADS_REG_REF,   ADS_REF_VALUE, "REF") < 0)         return -1;
    if (ads_write_verify(ADS_REG_MODE4,
                         mux_for_channel(channel) | ADS_GAIN_CODE, "MODE4") < 0)
        return -1;
    return 0;
}

static int ads_init(unsigned int channel)
{
    uint8_t id = 0;

    deselect_cs();
    usleep(1000);

    if (ads_command(ADS_CMD_RESET) < 0) {
        fprintf(stderr, "ADS reset failed\n");
        return -1;
    }
    usleep(10000);

    if (ads_read_reg(ADS_REG_ID, &id) < 0 || (id & 0xF0U) != 0x60U) {
        fprintf(stderr, "ADS ID read failed (ID=0x%02X)\n", id);
        return -1;
    }
    fprintf(stderr, "ADS ID=0x%02X\n", id);     /* stderr: stdout is CSV only */

    if (ads_configure(channel) < 0)
        return -1;

    fprintf(stderr,
            "ADS MODE0=0x%02X MODE1=0x%02X (pulse, DELAY code %u) REF=0x%02X GAIN code 0x%X\n",
            ADS_MODE0_40000SPS, ADS_MODE1_VALUE, ADS_DELAY_CODE,
            ADS_REF_VALUE, ADS_GAIN_CODE);
    return 0;
}

static int ads_select_channel(unsigned int channel)
{
    uint8_t value = mux_for_channel(channel) | ADS_GAIN_CODE;

    for (unsigned int attempt = 0; attempt < MUX_WRITE_RETRIES; ++attempt) {
        if (ads_write_verify(ADS_REG_MODE4, value, "MODE4") == 0) {
            if (attempt > 0)
                dbg_mux_retry += attempt;
            return 0;
        }
        deselect_cs();
        usleep(100);
    }

    dbg_mux_reset_fallback++;
    rt_log("MODE4 write failed %u times; RESET + reconfigure (fallback #%llu)\n",
           MUX_WRITE_RETRIES, (unsigned long long)dbg_mux_reset_fallback);

    deselect_cs();
    if (ads_command(ADS_CMD_RESET) < 0)
        return -1;
    usleep(ADS_RESET_SETTLE_US);
    return ads_configure(channel);
}

/*
 * Bring the ADC back to a fully verified configuration on `channel`.
 * First try to rewrite/verify every register; if that fails, RESET and
 * configure from scratch.
 */
static int adc_restore(unsigned int channel)
{
    if (ads_configure(channel) == 0)
        return 0;

    deselect_cs();
    if (ads_command(ADS_CMD_RESET) < 0)
        return -1;
    usleep(ADS_RESET_SETTLE_US);
    return ads_configure(channel);
}

/* Too many consecutive timeouts / tag failures: schedule a restore. */
static void adc_note_stall(const char *reason)
{
    uint64_t t = monotonic_us();
    if (adc_unknown || t - adc_last_restore_us < ADC_RESTORE_MIN_INTERVAL_US)
        return;
    dbg_adc_stall++;
    adc_unknown = 1;
    adc_retry_at = t;
    rt_log("[ADC] stall detected (%s) count=%llu -> restoring configuration\n",
           reason, (unsigned long long)dbg_adc_stall);
}

/* ------------------------------------------------------------------ */
/* Robust statistics (unchanged)                                       */
/* ------------------------------------------------------------------ */

static int compare_i32(const void *a, const void *b)
{
    int32_t va = *(const int32_t *)a;
    int32_t vb = *(const int32_t *)b;
    return (va > vb) - (va < vb);
}

static double median_i32(const int32_t *src, uint32_t n)
{
    if (n == 0U)
        return 0.0;
    int32_t tmp[ROBUST_MAX_PAIRS];
    if (n > ROBUST_MAX_PAIRS)
        n = ROBUST_MAX_PAIRS;
    memcpy(tmp, src, n * sizeof(tmp[0]));
    qsort(tmp, n, sizeof(tmp[0]), compare_i32);
    if (n & 1U)
        return (double)tmp[n / 2U];
    return 0.5 * ((double)tmp[n / 2U - 1U] + (double)tmp[n / 2U]);
}

static double mad_i32(const int32_t *src, uint32_t n, double median)
{
    if (n == 0U)
        return 0.0;
    int32_t dev[ROBUST_MAX_PAIRS];
    if (n > ROBUST_MAX_PAIRS)
        n = ROBUST_MAX_PAIRS;
    for (uint32_t i = 0; i < n; ++i) {
        double d = fabs((double)src[i] - median);
        if (d > 2147483647.0)
            d = 2147483647.0;
        dev[i] = (int32_t)llround(d);
    }
    return median_i32(dev, n);
}

static void accumulate_pair(struct channel_state *channel,
                            int32_t high_raw, int32_t low_raw)
{
    channel->high_sum += high_raw;
    channel->low_sum += low_raw;
    channel->vdiff_sum += ((int64_t)high_raw - low_raw) / 2;
    channel->sample_count++;

    if (channel->pair_count < ROBUST_MAX_PAIRS) {
        channel->high_buf[channel->pair_count] = high_raw;
        channel->low_buf[channel->pair_count] = low_raw;
        channel->pair_count++;
    }
}

static void reset_channel_average(struct channel_state *channel)
{
    channel->high_sum = 0;
    channel->low_sum = 0;
    channel->vdiff_sum = 0;
    channel->sample_count = 0;
    channel->pair_count = 0;
}

static void robust_pair_mean(struct channel_state *channel,
                             int64_t *high_mean, int64_t *low_mean,
                             int64_t *vdiff_mean, uint32_t *accepted_count)
{
    uint32_t n = channel->pair_count;

    if (n == 0U) {
        *high_mean = *low_mean = *vdiff_mean = 0;
        *accepted_count = 0U;
        return;
    }

    double med_h = median_i32(channel->high_buf, n);
    double med_l = median_i32(channel->low_buf, n);
    double thr_h = fmax(ROBUST_MIN_THRESHOLD,
                        ROBUST_MAD_K * 1.4826 * mad_i32(channel->high_buf, n, med_h));
    double thr_l = fmax(ROBUST_MIN_THRESHOLD,
                        ROBUST_MAD_K * 1.4826 * mad_i32(channel->low_buf, n, med_l));

    int64_t sum_h = 0, sum_l = 0;
    uint32_t good = 0U, edge_spikes = 0U, rejected = 0U;

    for (uint32_t i = 0; i < n; ++i) {
        int bad_h = fabs((double)channel->high_buf[i] - med_h) > thr_h;
        int bad_l = fabs((double)channel->low_buf[i] - med_l) > thr_l;
        edge_spikes += (uint32_t)bad_h + (uint32_t)bad_l;
        if (bad_h || bad_l) {
            rejected++;
            continue;
        }
        sum_h += channel->high_buf[i];
        sum_l += channel->low_buf[i];
        good++;
    }

    channel->spike_edge_count = edge_spikes;
    channel->spike_reject_count = rejected;
    channel->spike_fallback_count = 0U;

    if (good == 0U) {
        channel->spike_fallback_count = 1U;
        *high_mean = channel->high_sum / (int64_t)channel->sample_count;
        *low_mean = channel->low_sum / (int64_t)channel->sample_count;
        *vdiff_mean = channel->vdiff_sum / (int64_t)channel->sample_count;
        *accepted_count = channel->sample_count;
        return;
    }

    *high_mean = sum_h / (int64_t)good;
    *low_mean = sum_l / (int64_t)good;
    *vdiff_mean = (*high_mean - *low_mean) / 2;
    *accepted_count = good;
}

static int32_t code_to_uv(int64_t code)
{
    int64_t uv = code * ADS_VREF_UV * ADS_GAIN_DEN;
    uv /= ADS_CODE_FS * ADS_GAIN_NUM;
    return (int32_t)uv;
}

static int read_board_temp_mC(void)
{
    int fd = open("/sys/class/thermal/thermal_zone0/temp", O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;
    char buffer[32];
    ssize_t length = read(fd, buffer, sizeof(buffer) - 1U);
    close(fd);
    if (length <= 0)
        return -1;
    buffer[length] = '\0';
    char *end = NULL;
    long value = strtol(buffer, &end, 10);
    return end == buffer ? -1 : (int)value;
}

/* Fifth-order calibration: measured angle T [mdeg] -> corrected C [mdeg]. */
static double fit_angle_mdeg(double t)
{
    return ((((-4.20529061e-17 * t
               - 7.57486695e-13) * t
              + 9.26577767e-9) * t
             - 1.15097020e-5) * t
            + 0.916180507) * t
           - 0.568154573;
}

/* ------------------------------------------------------------------ */
/* TCP command server (runs in the I/O thread)                         */
/* ------------------------------------------------------------------ */

static int open_tcp_server(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    if (fd < 0) {
        perror("socket");
        return -1;
    }
    int enable = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable)) < 0) {
        perror("setsockopt(SO_REUSEADDR)");
        close(fd);
        return -1;
    }
    struct sockaddr_in local;
    memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&local, sizeof(local)) < 0) {
        perror("bind");
        close(fd);
        return -1;
    }
    if (listen(fd, TCP_MAX_CLIENTS) < 0) {
        perror("listen");
        close(fd);
        return -1;
    }
    return fd;
}

static void close_tcp_client(struct tcp_client *client)
{
    if (client->fd >= 0)
        close(client->fd);
    client->fd = -1;
    client->used = 0;
}

static void send_all_nonblocking(int fd, const char *buffer, size_t length)
{
    size_t sent = 0;
    while (sent < length) {
        ssize_t n = send(fd, buffer + sent, length - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        break;
    }
}

/*
 * #deg? : LPF + 5th-order fit + offset [mdeg]   (same as the previous firmware)
 * #vol? : LPF output [mV]
 * NODATA before the first report, STALE when acquisition has stopped
 * producing valid reports.
 */
static void handle_tcp_command(int fd, const char *command,
                               const struct report_snapshot *s, int stale)
{
    char response[160];
    int length;

    if (command[0] == '\0')
        return;

    int is_deg = strcmp(command, "#deg?") == 0;
    int is_vol = strcmp(command, "#vol?") == 0;

    if (strcmp(command, "quit") == 0 || strcmp(command, "exit") == 0) {
        length = snprintf(response, sizeof(response), "BYE\r\n");
    } else if ((is_deg || is_vol) && s->seq == 0U) {
        length = snprintf(response, sizeof(response), "NODATA\r\n");
    } else if ((is_deg || is_vol) && stale) {
        length = snprintf(response, sizeof(response), "STALE\r\n");
    } else if (is_deg) {
        length = snprintf(response, sizeof(response),
                          "CH1=%.3f mdeg,CH2=%.3f mdeg\r\n",
                          s->ch1_lpf_mdeg + offset_ch1,
                          s->ch2_lpf_mdeg + offset_ch2);
    } else if (is_vol) {
        length = snprintf(response, sizeof(response),
                          "CH1=%.6f mV,CH2=%.6f mV\r\n",
                          s->ch1_lpf_uv / 1000.0, s->ch2_lpf_uv / 1000.0);
    } else {
        length = snprintf(response, sizeof(response), "ERR\r\n");
    }

    if (length > 0)
        send_all_nonblocking(fd, response, (size_t)length);
}

static void service_tcp_clients(struct io_state *io,
                                const struct report_snapshot *s, int stale)
{
    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_length = sizeof(peer);
        int client_fd = accept4(io->server_fd, (struct sockaddr *)&peer,
                                &peer_length, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (client_fd < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                perror("accept4");
            break;
        }

        int slot = -1;
        for (int i = 0; i < TCP_MAX_CLIENTS; ++i) {
            if (io->clients[i].fd < 0) {
                slot = i;
                break;
            }
        }
        if (slot < 0) {
            static const char busy[] = "BUSY\r\n";
            send_all_nonblocking(client_fd, busy, sizeof(busy) - 1U);
            close(client_fd);
            continue;
        }

        io->clients[slot].fd = client_fd;
        io->clients[slot].used = 0;
        static const char welcome[] = "CONNECTED: use #deg? or #vol?\r\n";
        send_all_nonblocking(client_fd, welcome, sizeof(welcome) - 1U);
    }

    for (int i = 0; i < TCP_MAX_CLIENTS; ++i) {
        struct tcp_client *client = &io->clients[i];
        if (client->fd < 0)
            continue;

        for (;;) {
            char temp[64];
            ssize_t n = recv(client->fd, temp, sizeof(temp), 0);
            if (n == 0) {
                close_tcp_client(client);
                break;
            }
            if (n < 0) {
                if (errno == EINTR)
                    continue;
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                    break;
                close_tcp_client(client);
                break;
            }

            for (ssize_t j = 0; j < n; ++j) {
                unsigned char c = (unsigned char)temp[j];
                if (c == 0xFFU)
                    continue; /* Telnet negotiation */

                if (c == '\r' || c == '\n') {
                    if (client->used > 0U) {
                        client->rx[client->used] = '\0';
                        handle_tcp_command(client->fd, client->rx, s, stale);
                        if (strcmp(client->rx, "quit") == 0 ||
                            strcmp(client->rx, "exit") == 0) {
                            close_tcp_client(client);
                            break;
                        }
                        client->used = 0;
                    }
                    continue;
                }

                if (client->used + 1U < sizeof(client->rx)) {
                    client->rx[client->used++] = (char)c;
                } else {
                    client->used = 0;
                    static const char error[] = "ERR command too long\r\n";
                    send_all_nonblocking(client->fd, error, sizeof(error) - 1U);
                }
            }
            if (client->fd < 0)
                break;
        }
    }
}

/* ------------------------------------------------------------------ */
/* I/O thread: CSV, stats, log ring, temperature, TCP.                 */
/* Never touches the ADC.                                              */
/* ------------------------------------------------------------------ */

static void *io_thread_main(void *arg)
{
    struct io_state *io = arg;
    uint64_t last_seq = 0;
    double temp_lpf_mC = -1.0;
    double last_elapsed_s = 0.0;
    int temp_lpf_initialized = 0;
    int csv_ok = 1;
    uint64_t io_start_us = monotonic_us();
    uint64_t last_stale_warn_us = 0;

    while (running) {
        usleep(IO_TICK_US);
        log_drain();

        struct report_snapshot s;
        pthread_mutex_lock(&report_lock);
        s = report_shared;
        pthread_mutex_unlock(&report_lock);

        if (s.seq != last_seq) {
            last_seq = s.seq;

            int board_temp_mC = read_board_temp_mC();
            double dt = s.elapsed_s - last_elapsed_s;
            last_elapsed_s = s.elapsed_s;
            if (board_temp_mC >= 0) {
                if (!temp_lpf_initialized) {
                    temp_lpf_mC = (double)board_temp_mC;
                    temp_lpf_initialized = 1;
                } else if (dt > 0.0) {
                    double alpha = dt / (LPF_TAU_SECONDS + dt);
                    temp_lpf_mC += alpha * ((double)board_temp_mC - temp_lpf_mC);
                }
            }

            if (csv_ok) {
                int rc = printf("%.3f,%d,%.1f,"
                       "%lld,%lld,%ld,%.3f,%.3f,%.3f,"
                       "%lld,%lld,%ld,%.3f,%.3f,%.3f,"
                       "%u,%u,%u,%u,%u,%u,%u,%u\n",
                       s.elapsed_s, board_temp_mC,
                       temp_lpf_initialized ? temp_lpf_mC : -1.0,
                       (long long)s.ch1_high, (long long)s.ch1_low, (long)s.ch1_uv,
                       s.ch1_mdeg, s.ch1_lpf_mdeg, s.ch1_lpf_mdeg + offset_ch1,
                       (long long)s.ch2_high, (long long)s.ch2_low, (long)s.ch2_uv,
                       s.ch2_mdeg, s.ch2_lpf_mdeg, s.ch2_lpf_mdeg + offset_ch2,
                       s.ch1_spike_edge, s.ch1_spike_reject, s.ch1_spike_fallback, s.ch1_accepted,
                       s.ch2_spike_edge, s.ch2_spike_reject, s.ch2_spike_fallback, s.ch2_accepted);
                if (rc < 0 || fflush(stdout) != 0) {
                    csv_ok = 0;     /* SIGPIPE is ignored: keep measuring, TCP still works */
                    fprintf(stderr, "stdout closed (%s); CSV output stopped\n", strerror(errno));
                }
            }

            fprintf(stderr,
                    "samples: CH1=%u acc=%u rej=%u | CH2=%u acc=%u rej=%u | "
                    "missed=%llu drdy_to=%llu tag_fail=%llu late=%llu rdata=%llu unpaired=%llu "
                    "mux_retry=%llu mux_reset=%llu switch_fail=%llu edge_drop=%llu drdy_drop=%llu "
                    "adc_stall=%llu adc_restore=%llu adc_restore_fail=%llu\n",
                    s.ch1_count, s.ch1_accepted, s.ch1_spike_reject,
                    s.ch2_count, s.ch2_accepted, s.ch2_spike_reject,
                    (unsigned long long)s.missed, (unsigned long long)s.drdy_timeout,
                    (unsigned long long)s.tag_fail, (unsigned long long)s.late_read,
                    (unsigned long long)s.rdata_fail, (unsigned long long)s.unpaired,
                    (unsigned long long)s.mux_retry, (unsigned long long)s.mux_reset,
                    (unsigned long long)s.switch_fail, (unsigned long long)s.edge_dropped,
                    (unsigned long long)s.drdy_dropped,
                    (unsigned long long)s.adc_stall, (unsigned long long)s.adc_restore,
                    (unsigned long long)s.adc_restore_fail);
        }

        /* Staleness: no valid report for tm.stale_us (also before the first one). */
        uint64_t now = monotonic_us();
        uint64_t ref_us = s.seq != 0U ? s.publish_us : io_start_us;
        uint64_t age_us = now > ref_us ? now - ref_us : 0U;
        int stale = age_us > tm.stale_us;
        if (stale && now - last_stale_warn_us >= 1000000ULL) {
            last_stale_warn_us = now;
            fprintf(stderr, "[STALE] no valid report for %.1f s\n",
                    (double)age_us / 1000000.0);
        }

        if (io->server_fd >= 0)
            service_tcp_clients(io, &s, stale);
    }

    log_drain();
    return NULL;
}

/* ------------------------------------------------------------------ */

static void cleanup(void)
{
    stop_hardware_pwm();
    if (chip_select.fd >= 0) {
        deselect_cs();
        close(chip_select.fd);
    }
    if (drdy.fd >= 0)
        close(drdy.fd);
    if (leftfb.fd >= 0)
        close(leftfb.fd);
    if (spi_fd >= 0)
        close(spi_fd);
}

static void try_realtime(void)
{
    struct sched_param sp = { .sched_priority = RT_PRIORITY };
    if (sched_setscheduler(0, SCHED_FIFO, &sp) < 0)
        fprintf(stderr, "SCHED_FIFO not available (%s); continuing\n", strerror(errno));
    if (mlockall(MCL_CURRENT | MCL_FUTURE) < 0)
        fprintf(stderr, "mlockall failed (%s); continuing\n", strerror(errno));
}

/* Priority inheritance: the I/O thread must not stall the acquisition thread. */
static int report_lock_init(void)
{
    pthread_mutexattr_t attr;
    if (pthread_mutexattr_init(&attr) != 0)
        return -1;
    if (pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT) != 0)
        fprintf(stderr, "PTHREAD_PRIO_INHERIT not available; using a plain mutex\n");
    int rc = pthread_mutex_init(&report_lock, &attr);
    pthread_mutexattr_destroy(&attr);
    return rc == 0 ? 0 : -1;
}

static int start_io_thread(pthread_t *tid, struct io_state *io)
{
    /* Explicit SCHED_OTHER: the thread must not inherit SCHED_FIFO. */
    pthread_attr_t attr;
    struct sched_param sp = { .sched_priority = 0 };
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_OTHER);
    pthread_attr_setschedparam(&attr, &sp);
    pthread_attr_setstacksize(&attr, IO_THREAD_STACK_BYTES);
    int rc = pthread_create(tid, &attr, io_thread_main, io);
    pthread_attr_destroy(&attr);
    if (rc != 0) {
        fprintf(stderr, "pthread_create: %s\n", strerror(rc));
        return -1;
    }
    return 0;
}

static int parse_ulong(const char *text, unsigned long min, unsigned long max,
                       unsigned long *out)
{
    char *end = NULL;
    errno = 0;
    unsigned long value = strtoul(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || value < min || value > max)
        return -1;
    *out = value;
    return 0;
}

int main(int argc, char **argv)
{
    unsigned long port_arg = DEFAULT_TCP_PORT;
    unsigned long freq_arg = DEFAULT_FREQ_HZ;
    int chip_fd = -1;
    int exit_code = EXIT_SUCCESS;
    struct io_state io;
    pthread_t io_tid;
    int io_started = 0;

    io.server_fd = -1;
    for (int i = 0; i < TCP_MAX_CLIENTS; ++i) {
        io.clients[i].fd = -1;
        io.clients[i].used = 0;
    }

    if ((argc > 1 && parse_ulong(argv[1], 1UL, 65535UL, &port_arg) < 0) ||
        (argc > 2 && parse_ulong(argv[2], FREQ_MIN_HZ, FREQ_MAX_HZ, &freq_arg) < 0)) {
        fprintf(stderr, "usage: %s [tcp_port 1..65535] [freq_hz %u..%u]\n",
                argv[0], FREQ_MIN_HZ, FREQ_MAX_HZ);
        return EXIT_FAILURE;
    }
    uint16_t tcp_port = (uint16_t)port_arg;
    unsigned int freq_hz = (unsigned int)freq_arg;

    if (timing_init(freq_hz, ADS_DELAY_CODE) < 0)
        return EXIT_FAILURE;
    if (check_environment() < 0)
        return EXIT_FAILURE;
    if (report_lock_init() < 0) {
        fprintf(stderr, "mutex initialisation failed\n");
        return EXIT_FAILURE;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);
    signal(SIGPIPE, SIG_IGN);       /* a closed stdout pipe must not kill the process */
    atexit(cleanup);
    try_realtime();

    chip_fd = open(GPIO_CHIP, O_RDONLY | O_CLOEXEC);
    if (chip_fd < 0) {
        perror(GPIO_CHIP);
        return EXIT_FAILURE;
    }

    int used = gpio_line_used(chip_fd, GPIO_PWM_LEFT);
    if (used != 0) {
        fprintf(stderr, used > 0 ? "refusing to start: GPIO18 is claimed by another consumer\n"
                                 : "cannot query GPIO18 line info\n");
        close(chip_fd);
        return EXIT_FAILURE;
    }

    const unsigned int cs_offsets[] = { GPIO_ADC_CS1, GPIO_ADC_CS2 };
    const unsigned int drdy_offsets[] = { GPIO_ADC_DRDY };
    const unsigned int leftfb_offsets[] = { GPIO_LEFT_FB };

    if (gpio_request(chip_fd, cs_offsets, 2, GPIO_V2_LINE_FLAG_OUTPUT,
                     0x3, 0, "ads-cs", &chip_select) < 0 ||
        gpio_request(chip_fd, drdy_offsets, 1,
                     GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_FALLING,
                     0, DRDY_EVENT_BUFFER, "ads-drdy", &drdy) < 0 ||
        gpio_request(chip_fd, leftfb_offsets, 1,
                     GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
                     GPIO_V2_LINE_FLAG_EDGE_FALLING | GPIO_V2_LINE_FLAG_BIAS_DISABLED,
                     0, EDGE_EVENT_BUFFER, "left-fb", &leftfb) < 0) {
        close(chip_fd);
        return EXIT_FAILURE;
    }
    close(chip_fd);

    /* Both event fds are read non-blocking (always after poll, or to drain). */
    fcntl(leftfb.fd, F_SETFL, fcntl(leftfb.fd, F_GETFL) | O_NONBLOCK);
    fcntl(drdy.fd, F_SETFL, fcntl(drdy.fd, F_GETFL) | O_NONBLOCK);

    spi_fd = open(SPI_DEVICE, O_RDWR | O_CLOEXEC);
    if (spi_fd < 0) {
        perror(SPI_DEVICE);
        return EXIT_FAILURE;
    }

    uint32_t mode = SPI_MODE_1 | SPI_NO_CS;
    uint8_t bits = 8;
    uint32_t speed = SPI_SPEED_HZ;
    if (ioctl(spi_fd, SPI_IOC_WR_MODE32, &mode) < 0 ||
        ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        perror("SPI configuration");
        return EXIT_FAILURE;
    }

    unsigned int selected_channel = 0;

    /* Configure the ADC BEFORE the PWM starts (START pulses follow the PWM). */
    if (ads_init(selected_channel) < 0)
        return EXIT_FAILURE;

    io.server_fd = open_tcp_server(tcp_port);
    if (io.server_fd < 0) {
        fprintf(stderr, "TCP server startup failed on port %u\n", tcp_port);
        return EXIT_FAILURE;
    }
    fprintf(stderr, "TCP command server listening on port %u (up to %u clients)\n",
            tcp_port, TCP_MAX_CLIENTS);

    puts("time,Temp_raw_mC,Temp_LPF_mC,"
         "CH1_HIGH_raw,CH1_LOW_raw,CH1_VDIFF_raw_uV,"
         "CH1_VDIFF_mdeg,CH1_LPF_fitted_mdeg,CH1_LPF_fitted_mdeg_offset,"
         "CH2_HIGH_raw,CH2_LOW_raw,CH2_VDIFF_raw_uV,"
         "CH2_VDIFF_mdeg,CH2_LPF_fitted_mdeg,CH2_LPF_fitted_mdeg_offset,"
         "CH1_spike_edge,CH1_spike_reject,CH1_spike_fallback,CH1_accepted,"
         "CH2_spike_edge,CH2_spike_reject,CH2_spike_fallback,CH2_accepted");
    fflush(stdout);

    fprintf(stderr,
            "GPIO18 hardware PWM %u Hz, RANGE=%u DUTY=%u (50 %%), RIGHT inverted on board | "
            "phase from LEFT_FB edges, DRDY-edge window %llu..%llu us | "
            "ADC: HW START via XOR, pulse mode, DELAY code 0x%X, REF=%s, GAIN code 0x%X | "
            "CH batch=%u pairs | output ~0.1 s | stale after %.1f s\n",
            tm.freq_hz, tm.pwm_range, tm.pwm_duty,
            (unsigned long long)tm.dt_min_us, (unsigned long long)tm.dt_max_us,
            ADS_DELAY_CODE, USE_REF5040 ? "REF5040" : "AVDD(ratiometric)",
            ADS_GAIN_CODE, CHANNEL_BATCH_PAIRS, (double)tm.stale_us / 1000000.0);

    if (start_io_thread(&io_tid, &io) < 0)
        return EXIT_FAILURE;
    io_started = 1;
    log_deferred = 1;       /* from here on the acquisition thread never writes to stderr */

    struct channel_state channels[2] = {0};
    unsigned int channel_batch_count = 0U;
    unsigned int settle_pairs_left = MUX_SETTLE_PAIRS;
    unsigned int warmup_pairs = WARMUP_PAIRS;
    int report_ready = 0;
    uint64_t pwm_epoch = 0;
    uint64_t missed_cycles = 0;
    uint64_t report_seq = 0;
    double ch1_vdiff_lpf_uv = 0.0, ch2_vdiff_lpf_uv = 0.0;
    int lpf_initialized = 0;

    if (start_hardware_pwm(&pwm_epoch) < 0) {
        exit_code = EXIT_FAILURE;
        goto shutdown;
    }

    drdy_drain();
    edge_drain();

    uint64_t last_report = pwm_epoch;
    uint64_t last_drdy_us = pwm_epoch;
    uint64_t next_selfcheck = pwm_epoch + SELFCHECK_PERIOD_US;

    /* HIGH-phase sample waiting for its LOW partner */
    int have_high = 0;
    int32_t pending_high_raw = 0;
    uint64_t pending_high_us = 0;
    uint64_t last_pair_us = 0;

    while (running) {
        struct channel_state *channel = &channels[selected_channel];
        uint64_t now = monotonic_us();

        /* -------- 0. PWM register self-check ------------------------- */
        if (now >= next_selfcheck) {
            next_selfcheck = now + SELFCHECK_PERIOD_US;
            if (!excitation_ok()) {
                pwm_regs[PWM_CTL] = 0;
                peripheral_barrier();
                rt_log("FAULT: PWM registers changed underneath the firmware "
                       "(audio? overlay? another process?) - excitation stopped, exiting\n");
                exit_code = EXIT_FAILURE;
                break;
            }
        }

        /* -------- 0b. ADC state unknown -> restore and verify --------- */
        if (adc_unknown && now >= adc_retry_at) {
            dbg_adc_restore++;
            if (adc_restore(selected_channel) == 0) {
                adc_unknown = 0;
                settle_pairs_left = MUX_SETTLE_PAIRS;
                stall_timeouts = 0U;
                stall_tag_fails = 0U;
                rt_log("[ADC] configuration restored and verified on CH%u (restore #%llu)\n",
                       selected_channel + 1U, (unsigned long long)dbg_adc_restore);
            } else {
                dbg_adc_restore_fail++;
                adc_retry_at = monotonic_us() + ADC_RETRY_BACKOFF_US;
                rt_log("[ADC] restore failed (fail #%llu); retry in %llu ms\n",
                       (unsigned long long)dbg_adc_restore_fail,
                       (unsigned long long)(ADC_RETRY_BACKOFF_US / 1000ULL));
            }
            have_high = 0;
            drdy_drain();
            adc_last_restore_us = monotonic_us();
            last_drdy_us = adc_last_restore_us;
        }

        /* -------- 1. wait for a conversion result (one per edge) ------- */
        uint64_t drdy_us = 0;
        int rc = wait_events(&drdy_us);
        if (rc == -2) {
            rt_log("FAULT: GPIO event fd error - exiting\n");
            exit_code = EXIT_FAILURE;
            break;
        }
        if (rc <= 0) {
            uint64_t t = monotonic_us();
            if (t - last_drdy_us > tm.drdy_timeout_us) {
                dbg_drdy_timeout++;
                have_high = 0;
                last_drdy_us = t;   /* one count per timeout period */
                stall_timeouts++;
                if ((dbg_drdy_timeout % 100ULL) == 1ULL)
                    rt_log("[DBG] no DRDY for %llu us (count=%llu): START path / H5 1-2 / "
                           "EXC_EN watchdog tripped / ADC reset?\n",
                           (unsigned long long)tm.drdy_timeout_us,
                           (unsigned long long)dbg_drdy_timeout);
                if (stall_timeouts >= ADC_STALL_TIMEOUTS)
                    adc_note_stall("no DRDY");
            }
            continue;
        }
        last_drdy_us = drdy_us;
        stall_timeouts = 0U;

        /* -------- 2. tag the phase from the LEFT_FB edge -------------- */
        int high = 0;
        if (tag_phase(drdy_us, &high) < 0) {
            dbg_tag_fail++;
            have_high = 0;
            missed_cycles++;
            stall_tag_fails++;
            if ((dbg_tag_fail % 100ULL) == 1ULL)
                rt_log("[DBG] phase tag failed count=%llu (LEFT_FB edges missing or "
                       "DRDY outside %llu..%llu us after the edge)\n",
                       (unsigned long long)dbg_tag_fail,
                       (unsigned long long)tm.dt_min_us, (unsigned long long)tm.dt_max_us);
            if (stall_tag_fails >= ADC_STALL_TAG_FAILS)
                adc_note_stall("DRDY not following START");
            continue;
        }
        stall_tag_fails = 0U;

        /* -------- 3. read the result -------------------------------- */
        int32_t raw = 0;
        if (ads_read_data(&raw) < 0) {
            dbg_rdata_fail++;
            have_high = 0;
            missed_cycles++;
            if ((dbg_rdata_fail % 100ULL) == 1ULL)
                rt_log("[DBG] RDATA/CRC fail count=%llu\n",
                       (unsigned long long)dbg_rdata_fail);
            continue;
        }
        /*
         * Late read: the next conversion may have replaced the data.
         *  - a newer DRDY event is already queued, or
         *  - the read finished too close to (or after) the next expected DRDY
         *    (time-based, independent of when the kernel delivers the event).
         */
        if (drdy_pending() ||
            monotonic_us() + RDATA_MARGIN_US > drdy_us + tm.half_us) {
            dbg_late_read++;
            have_high = 0;
            missed_cycles++;
            continue;
        }

        /* -------- 4. pair HIGH then LOW ----------------------------- */
        if (high) {
            pending_high_raw = raw;
            pending_high_us = drdy_us;
            have_high = 1;
            continue;
        }

        if (!have_high) {
            dbg_unpaired++;
            continue;
        }
        have_high = 0;

        uint64_t gap = drdy_us - pending_high_us;
        if (gap < tm.pair_min_us || gap > tm.pair_max_us) {
            dbg_unpaired++;
            missed_cycles++;
            continue;
        }

        if (last_pair_us != 0U) {
            uint64_t period_us = tm.half_us * 2U;
            uint64_t periods = (drdy_us - last_pair_us + period_us / 2U) / period_us;
            if (periods > 1U)
                missed_cycles += periods - 1U;
        }
        last_pair_us = drdy_us;
        dbg_pairs_ok++;

        /* MUX / configuration not verified: do not attribute data to a channel. */
        if (adc_unknown)
            continue;

        if (warmup_pairs > 0U) {
            warmup_pairs--;
            continue;
        }
        if (settle_pairs_left > 0U) {
            settle_pairs_left--;
            continue;
        }

        accumulate_pair(channel, pending_high_raw, raw);
        channel_batch_count++;

        /* -------- 5. channel batch complete -> switch MUX ------------ */
        if (channel_batch_count >= CHANNEL_BATCH_PAIRS) {
            unsigned int next_channel = selected_channel ^ 1U;

            if (ads_select_channel(next_channel) < 0) {
                /*
                 * The MUX may or may not have moved (e.g. write OK but
                 * read-back failed, or RESET left the defaults). Treat the
                 * ADC state as unknown: stop accumulating until step 0b has
                 * restored and verified the configuration on the current
                 * channel; the switch is then retried by the next pair.
                 */
                dbg_switch_fail++;
                missed_cycles++;
                have_high = 0;
                adc_unknown = 1;
                adc_retry_at = monotonic_us() + SWITCH_RETRY_BACKOFF_US;
                drdy_drain();
                continue;
            }

            unsigned int completed_channel = selected_channel;
            selected_channel = next_channel;
            channel_batch_count = 0U;
            settle_pairs_left = MUX_SETTLE_PAIRS;
            have_high = 0;
            drdy_drain();   /* a conversion may have completed during the write */

            if (completed_channel == 1U)
                report_ready = 1;
        }

        /* -------- 6. report: compute, publish, never print here ------ */
        now = monotonic_us();
        if (!report_ready)
            continue;
        if (now - last_report < REPORT_INTERVAL_US)
            continue;

        if (channels[0].sample_count == 0 || channels[1].sample_count == 0) {
            rt_log("[frame-no-data] CH1=%u CH2=%u missed=%llu drdy_to=%llu tag_fail=%llu "
                   "late=%llu rdata=%llu unpaired=%llu pairs_ok=%llu\n",
                   channels[0].sample_count, channels[1].sample_count,
                   (unsigned long long)missed_cycles,
                   (unsigned long long)dbg_drdy_timeout,
                   (unsigned long long)dbg_tag_fail,
                   (unsigned long long)dbg_late_read,
                   (unsigned long long)dbg_rdata_fail,
                   (unsigned long long)dbg_unpaired,
                   (unsigned long long)dbg_pairs_ok);
            last_report = now;
            report_ready = 0;
            continue;
        }

        struct report_snapshot s;
        memset(&s, 0, sizeof(s));

        int64_t ch1_vdiff_avg, ch2_vdiff_avg;
        robust_pair_mean(&channels[0], &s.ch1_high, &s.ch1_low, &ch1_vdiff_avg, &s.ch1_accepted);
        robust_pair_mean(&channels[1], &s.ch2_high, &s.ch2_low, &ch2_vdiff_avg, &s.ch2_accepted);

        s.ch1_uv = code_to_uv(ch1_vdiff_avg);
        s.ch2_uv = code_to_uv(ch2_vdiff_avg);
        s.ch1_mdeg = s.ch1_uv / SENSOR_UV_PER_MDEG;
        s.ch2_mdeg = s.ch2_uv / SENSOR_UV_PER_MDEG;

        double dt = (double)(now - last_report) / 1000000.0;
        if (!lpf_initialized) {
            ch1_vdiff_lpf_uv = (double)s.ch1_uv;
            ch2_vdiff_lpf_uv = (double)s.ch2_uv;
            lpf_initialized = 1;
        } else {
            double alpha = dt / (LPF_TAU_SECONDS + dt);
            ch1_vdiff_lpf_uv += alpha * ((double)s.ch1_uv - ch1_vdiff_lpf_uv);
            ch2_vdiff_lpf_uv += alpha * ((double)s.ch2_uv - ch2_vdiff_lpf_uv);
        }
        s.ch1_lpf_uv = ch1_vdiff_lpf_uv;
        s.ch2_lpf_uv = ch2_vdiff_lpf_uv;
        s.ch1_lpf_mdeg = fit_angle_mdeg(ch1_vdiff_lpf_uv / SENSOR_UV_PER_MDEG);
        s.ch2_lpf_mdeg = fit_angle_mdeg(ch2_vdiff_lpf_uv / SENSOR_UV_PER_MDEG);

        s.publish_us = now;
        s.elapsed_s = (double)(now - pwm_epoch) / 1000000.0;
        s.ch1_count = channels[0].sample_count;
        s.ch2_count = channels[1].sample_count;
        s.ch1_spike_edge = channels[0].spike_edge_count;
        s.ch1_spike_reject = channels[0].spike_reject_count;
        s.ch1_spike_fallback = channels[0].spike_fallback_count;
        s.ch2_spike_edge = channels[1].spike_edge_count;
        s.ch2_spike_reject = channels[1].spike_reject_count;
        s.ch2_spike_fallback = channels[1].spike_fallback_count;
        s.missed = missed_cycles;
        s.drdy_timeout = dbg_drdy_timeout;
        s.tag_fail = dbg_tag_fail;
        s.late_read = dbg_late_read;
        s.rdata_fail = dbg_rdata_fail;
        s.unpaired = dbg_unpaired;
        s.mux_retry = dbg_mux_retry;
        s.mux_reset = dbg_mux_reset_fallback;
        s.switch_fail = dbg_switch_fail;
        s.edge_dropped = dbg_edge_dropped;
        s.drdy_dropped = dbg_drdy_dropped;
        s.adc_stall = dbg_adc_stall;
        s.adc_restore = dbg_adc_restore;
        s.adc_restore_fail = dbg_adc_restore_fail;
        s.seq = ++report_seq;

        pthread_mutex_lock(&report_lock);
        report_shared = s;
        pthread_mutex_unlock(&report_lock);

        missed_cycles = 0;
        reset_channel_average(&channels[0]);
        reset_channel_average(&channels[1]);
        last_report = now;
        report_ready = 0;
    }

shutdown:
    running = 0;
    if (io_started)
        pthread_join(io_tid, NULL);
    log_deferred = 0;
    log_drain();            /* anything queued after the I/O thread's last tick */
    for (int i = 0; i < TCP_MAX_CLIENTS; ++i)
        close_tcp_client(&io.clients[i]);
    if (io.server_fd >= 0)
        close(io.server_fd);

    return exit_code;       /* atexit(cleanup) stops the PWM */
}
