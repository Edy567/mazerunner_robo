#include "fsl_device_registers.h"
#include "fsl_debug_console.h"
#include "board.h"
#include "app.h"
#include "fsl_pwm.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "hbridge.h"
#include "fsl_common.h"
#include "Config.h"
#include "fsl_gpio.h"    // pentru GPIO_PinRead
#include <stdint.h>
#include <stdbool.h>

/* ==========================================================
   CONFIGURARE
   ========================================================== */

#define RUN_MODE             1     /* 0 = doar citire senzori pe serial (motoare oprite), 1 = line follower */
#define DEBUG_LF             1     /* 0 = fara PRINTF in bucla (viteza maxima / fara consola)               */

#define LINE_ACTIVE_HIGH     1     /* 1 = bit 1 pe linie neagra, 0 = bit 0 pe linie neagra                  */
#define SENSORS_LEFT_TO_RIGHT 1    /* 1 = S10 stanga ... S17 dreapta; 0 = invers                            */

#define SWAP_MOTORS          0     /* 1 daca speed1/speed2 sunt inversate stanga/dreapta fizic              */
#define MOTOR_L_INVERT       0
#define MOTOR_R_INVERT       0

#define ALLOW_REVERSE        0     /* 0 = roti in [0, MAX_SPEED]; 1 = [MIN_SPEED, MAX_SPEED]                */
#define USE_BRAKE_ON_STOP    1     /* 0 = HbridgeSpeed(0,0), 1 = HbridgeBrake                               */

#define START_WAIT_MS        2000
#define LOOP_DT_MS           5

#define BASE_SPEED           30
#define MAX_SPEED            65
#define MIN_SPEED            (-25) /* folosit doar daca ALLOW_REVERSE == 1                                  */

#define TURN_RECOVERY_FAST   40    /* roata exterioara cand linia e pierduta                                */
#define TURN_RECOVERY_SLOW   0     /* roata interioara (negativa doar daca ALLOW_REVERSE == 1)              */

#define KP_X100              120
#define KD_X100              250

#define STRAIGHT_BONUS       0     /* boost de viteza cand |error| <= STRAIGHT_BAND (ex. 0..10)             */
#define STRAIGHT_BAND        5

#define LOST_STOP_MS         800   /* oprire daca nu vede linia continuu atat timp                          */
#define RESUME_AFTER_STOP    0     /* 1 = reporneste cand revede linia, 0 = ramane oprit pana la reset      */

#define STOP_ON_ALL_BLACK    1     /* 1 = oprire daca toti 8 senzorii vad linie > ALL_BLACK_STOP_MS         */
#define ALL_BLACK_STOP_MS    300
#define ALL_BLACK_MIN_COUNT  6     /* cati senzori activi conteaza ca "toti pe linie" (8 = strict, 6 = tolerant la zgomot) */

#define DEBUG_PERIOD_MS      100   /* perioada afisarii seriale (log senzori)                               */

/* ==========================================================
   UTILITARE
   ========================================================== */

#ifndef SystemCoreClock
extern uint32_t SystemCoreClock;
#endif

static inline void delay_us_blocking(uint32_t us)
{
    // Dacă SDK are funcție de delay, folosește-o pentru precizie:
    SDK_DelayAtLeastUs(us, SystemCoreClock);
}

static inline void delay_ms_blocking(uint32_t ms)
{
    SDK_DelayAtLeastUs(ms * 1000U, SystemCoreClock);
}

/* ==========================================================
   SENZORI — definește citirile S10…S17
   ========================================================== */

// Citește direct pinii declarați în pin_mux.h (BOARD_INITPINS_Sx_GPIO/_PIN)
static inline uint8_t raw_S10(void) { return GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN); }
static inline uint8_t raw_S11(void) { return GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN); }
static inline uint8_t raw_S12(void) { return GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN); }
static inline uint8_t raw_S13(void) { return GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN); }
static inline uint8_t raw_S14(void) { return GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN); }
static inline uint8_t raw_S15(void) { return GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN); }
static inline uint8_t raw_S16(void) { return GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN); }
static inline uint8_t raw_S17(void) { return GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN); }

uint8_t read_sensors(){
	uint8_t sensors = 0;
	if (raw_S10()) sensors |= (1 << 0);
	if (raw_S11()) sensors |= (1 << 1);
	if (raw_S12()) sensors |= (1 << 2);
	if (raw_S13()) sensors |= (1 << 3);
	if (raw_S14()) sensors |= (1 << 4);
	if (raw_S15()) sensors |= (1 << 5);
	if (raw_S16()) sensors |= (1 << 6);
	if (raw_S17()) sensors |= (1 << 7);

	return sensors;
}

void binprintf(uint8_t v)
{
    uint8_t mask=1<<((sizeof(uint8_t)<<3)-1);
    while(mask) {
    	PRINTF("%d", (v&mask ? 1 : 0));
        mask >>= 1;
    }
}

/* Intern: bit 7 = STANGA extrema, bit 0 = DREAPTA extrema, 1 = pe linie. */
static uint8_t normalize_sensors(uint8_t raw)
{
    uint8_t v = raw;

#if !LINE_ACTIVE_HIGH
    v = (uint8_t)~v;
#endif

#if SENSORS_LEFT_TO_RIGHT
    /* S10 (bit 0) e in stanga -> trebuie sa ajunga pe bit 7: inversam ordinea bitilor */
    {
        uint8_t r = 0;
        uint8_t i;
        for (i = 0; i < 8U; i++)
        {
            if (v & (uint8_t)(1U << i))
            {
                r |= (uint8_t)(1U << (7U - i));
            }
        }
        v = r;
    }
#endif

    return v;
}

/* ==========================================================
   MOTOARE
   ========================================================== */

static int16_t motor_clamp(int32_t v)
{
    if (v > 100)  { return 100;  }
    if (v < -100) { return -100; }
    return (int16_t)v;
}

/* left/right = roata logica STANGA/DREAPTA a robotului, interval [-100, 100] */
static void motor_set(int16_t left, int16_t right)
{
    int16_t l = motor_clamp(left);
    int16_t r = motor_clamp(right);
    int16_t s1;
    int16_t s2;

#if MOTOR_L_INVERT
    l = (int16_t)(-l);
#endif
#if MOTOR_R_INVERT
    r = (int16_t)(-r);
#endif

#if SWAP_MOTORS
    s1 = r;
    s2 = l;
#else
    s1 = l;
    s2 = r;
#endif

    HbridgeSpeed(&g_hbridge, s1, s2);
}

static void motor_stop(void)
{
#if USE_BRAKE_ON_STOP
    HbridgeBrake(&g_hbridge);
#else
    HbridgeSpeed(&g_hbridge, 0, 0);
#endif
}

/* ==========================================================
   EROARE LINIE
   ========================================================== */

/* Index = bit intern (bit 7 = stanga extrema -> negativ, bit 0 = dreapta extrema -> pozitiv). */
static const int32_t k_weights[8] = { 35, 25, 15, 5, -5, -15, -25, -35 };

/* Intoarce eroarea (stanga < 0, dreapta > 0) si numarul de senzori activi in *count.
 * count == 0 (linie pierduta) si count == 8 (linie lata / intersectie) intorc 0 si
 * trebuie tratate de apelant. */
static int32_t compute_line_error(uint8_t n, uint8_t *count)
{
    int32_t sum = 0;
    int32_t cnt = 0;
    uint8_t i;

    for (i = 0; i < 8U; i++)
    {
        if (n & (uint8_t)(1U << i))
        {
            sum += k_weights[i];
            cnt++;
        }
    }

    *count = (uint8_t)cnt;

    if ((cnt == 0) || (cnt == 8))
    {
        return 0;
    }
    return sum / cnt;
}

static int32_t clamp_speed(int32_t v)
{
#if ALLOW_REVERSE
    const int32_t lo = MIN_SPEED;
#else
    const int32_t lo = 0;
#endif
    if (v > MAX_SPEED) { return MAX_SPEED; }
    if (v < lo)        { return lo; }
    return v;
}

static int32_t abs32(int32_t v) { return (v < 0) ? -v : v; }

/* ==========================================================
   MAIN
   ========================================================== */

int main(void)
{
    BOARD_InitHardware();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();

    HbridgeInit(&g_hbridge,
                CTIMER0_PERIPHERAL,
                CTIMER0_PWM_PERIOD_CH,
                CTIMER0_PWM_1_CHANNEL,
                CTIMER0_PWM_2_CHANNEL,
                GPIO0, 24U,
                GPIO0, 27U);

    motor_stop();

    // Warm-up mic pentru stabilizare
    delay_ms_blocking(100);

#if DEBUG_LF
    PRINTF("Line Follower start, RUN_MODE=%d\r\n", RUN_MODE);
#endif

#if RUN_MODE
    delay_ms_blocking(START_WAIT_MS);
#endif

    int32_t  prev_error   = 0;
    int32_t  last_error   = 0;
    int8_t   last_dir     = 0;      /* -1 stanga, +1 dreapta, 0 necunoscut */
    uint32_t lost_ms      = 0;
    uint32_t all_black_ms = 0;
    bool     stopped      = false;
    uint32_t dbg_ms       = 0;
    uint32_t t_ms         = 0;
    const char *stop_reason = "-";
    bool     stop_logged  = false;

    while (1)
    {
        const uint8_t raw  = read_sensors();
        const uint8_t norm = normalize_sensors(raw);
        uint8_t count      = 0;
        const int32_t error = compute_line_error(norm, &count);

        int32_t left  = 0;
        int32_t right = 0;

#if RUN_MODE == 0
        (void)prev_error; (void)last_error; (void)last_dir; (void)lost_ms;
        (void)all_black_ms; (void)stopped; (void)left; (void)right;
        (void)stop_reason; (void)stop_logged;
        motor_stop();
#else
        if (count == 0U)
        {
            /* Linie pierduta: invartim spre ultima parte unde a fost vazuta */
            all_black_ms = 0;
            lost_ms += LOOP_DT_MS;

            if (lost_ms >= LOST_STOP_MS)
            {
                if (!stopped) { stop_reason = "LOST"; }
                stopped = true;
            }

            if (!stopped)
            {
                if (last_dir > 0)       /* linia a iesit pe dreapta -> viram dreapta */
                {
                    left  = TURN_RECOVERY_FAST;
                    right = TURN_RECOVERY_SLOW;
                }
                else if (last_dir < 0)
                {
                    left  = TURN_RECOVERY_SLOW;
                    right = TURN_RECOVERY_FAST;
                }
                else                    /* nu am vazut linia niciodata -> stam pe loc */
                {
                    left  = 0;
                    right = 0;
                }
            }
        }
        else
        {
            lost_ms = (lost_ms > 2U * LOOP_DT_MS) ? (lost_ms - 2U * LOOP_DT_MS) : 0U;

            if (count == 8U)
            {
                /* Linie lata / intersectie: drept, fara derivata (evita saltul) */
                prev_error = 0;
            }

            if (count >= ALL_BLACK_MIN_COUNT)
            {
                all_black_ms += LOOP_DT_MS;
#if STOP_ON_ALL_BLACK
                if (all_black_ms >= ALL_BLACK_STOP_MS)
                {
                    if (!stopped) { stop_reason = "ALL_BLACK"; }
                    stopped = true;
                }
#endif
            }
            else
            {
                /* scade incet (nu reset brusc) ca sa tolereze zgomotul senzorilor */
                all_black_ms = (all_black_ms > 2U * LOOP_DT_MS) ? (all_black_ms - 2U * LOOP_DT_MS) : 0U;
            }

            if (stopped)
            {
#if RESUME_AFTER_STOP
                /* Revazut linia (si, la all-black, nu mai e all-black) -> reluam */
                if (count < ALL_BLACK_MIN_COUNT || !STOP_ON_ALL_BLACK)
                {
                    stopped    = false;
                    prev_error = error;
                }
#endif
            }

            if (!stopped)
            {
                /* Conventie: linia in dreapta -> error > 0 -> correction > 0
                 * -> roata stanga accelereaza, dreapta incetineste -> robotul vireaza dreapta. */
                const int32_t derivative = error - prev_error;
                const int32_t correction = (KP_X100 * error + KD_X100 * derivative) / 100;
                int32_t target = BASE_SPEED;

                if (abs32(error) <= STRAIGHT_BAND)
                {
                    target += STRAIGHT_BONUS;
                }

                left  = target + correction;
                right = target - correction;

                prev_error = error;

                if (error != 0)
                {
                    last_error = error;
                    last_dir   = (last_error > 0) ? 1 : -1;
                }
            }
        }

        if (stopped)
        {
            motor_stop();
        }
        else
        {
            left  = clamp_speed(left);
            right = clamp_speed(right);
            motor_set((int16_t)left, (int16_t)right);
        }
#endif /* RUN_MODE */

#if DEBUG_LF
        t_ms += LOOP_DT_MS;
        dbg_ms += LOOP_DT_MS;
        if (dbg_ms >= DEBUG_PERIOD_MS || (stopped && !stop_logged))
        {
            dbg_ms = 0;
            PRINTF("t=%u raw(S17..S10)=", (unsigned)t_ms);
            binprintf(raw);
            PRINTF(" norm(L..R)=");
            binprintf(norm);
            PRINTF(" n=%u err=%d lost=%u blk=%u", (unsigned)count, (int)error,
                   (unsigned)lost_ms, (unsigned)all_black_ms);
#if RUN_MODE
            PRINTF(" L=%d R=%d", (int)left, (int)right);
            if (stopped)
            {
                PRINTF(" STOPPED(%s)", stop_reason);
                stop_logged = true;
            }
#endif
            PRINTF("\r\n");
        }
#else
        (void)dbg_ms; (void)t_ms; (void)stop_reason; (void)stop_logged;
#endif

        delay_ms_blocking(LOOP_DT_MS);
    }
}
