////////////////////////////////////////////////////////////////////////
//** ENGR-2350 Final Project
//** NAME: Niketh Nallamolu, Arjun Govindarajan

#include "engr2350_mspm0.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

// Settings

// Mode 0: drive, mode 1: test bumpers and encoders
#define MODE 0

#define PWM_PERIOD 800

#define BASE_PWM    240
#define REVERSE_PWM 225
#define TURN_PWM    240
#define CLEAR_PWM   225
#define MAX_PWM     320

// Left turn bias
#define LEFT_BIAS_MIN 12
#define LEFT_BIAS_MAX 45

#define RAMP_STEP 10

// Encoder movement distances
#define BACKUP_TICKS 200
#define TURN_TICKS   110
#define CLEAR_TICKS  110

// Recovery attempt limit
#define MAX_ATTEMPTS 4

// Timing: 1 tick = 10 ms
#define CONTROL_TIME 2
#define BRAKE_TIME   12
#define MOVE_TIMEOUT 250
#define FREE_TIMEOUT 3000

#define EN  (GPIO_PIN15 | GPIO_PIN16)
#define DIR (GPIO_PIN0 | GPIO_PIN8)

#define BUMP_A (GPIO_PIN7 | GPIO_PIN14)
#define BUMP_B (GPIO_PIN5 | GPIO_PIN21 | \
                GPIO_PIN23 | GPIO_PIN25)

#define LEDS (GPIO_PIN22 | GPIO_PIN26 | GPIO_PIN27)

// Variables

typedef enum {
    WAIT,
    CRUISE,
    BRAKE,
    BACKUP,
    TURN_AWAY,
    CLEAR
} State;

volatile State state = WAIT;

volatile uint32_t ticks = 0;
volatile uint32_t heartbeat = 0;
volatile uint32_t encL = 0;
volatile uint32_t encR = 0;

volatile uint8_t hit = 0;
volatile bool fault = false;

uint32_t stateTime = 0;
uint32_t controlTime = 0;

uint32_t startL = 0;
uint32_t startR = 0;

uint32_t stallTime = 0;
uint32_t stallL = 0;
uint32_t stallR = 0;

int pwmL = 0;
int pwmR = 0;

int attempts = 0;

// Helpers

int clamp(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

int ramp(int current, int target)
{
    return current + clamp(target - current, -RAMP_STEP, RAMP_STEP);
}

void LED(uint32_t color)
{
    GPIO_clearPins(GPIOB, LEDS);
    GPIO_setPins(GPIOB, color);
}

void enterState(State next)
{
    startL = encL;
    startR = encR;

    stateTime = ticks;

    stallTime = ticks;
    stallL = encL;
    stallR = encR;

    state = next;
}

uint32_t travel(void)
{
    return ((encL - startL) + (encR - startR)) / 2;
}

// Bumpers

uint8_t bumpers(void)
{
    uint32_t a = GPIO_readPins(GPIOA, BUMP_A);
    uint32_t b = GPIO_readPins(GPIOB, BUMP_B);

    uint8_t result = 0;

    if (!(a & GPIO_PIN7))  result |= 1;
    if (!(a & GPIO_PIN14)) result |= 2;
    if (!(b & GPIO_PIN5))  result |= 4;
    if (!(b & GPIO_PIN21)) result |= 8;
    if (!(b & GPIO_PIN23)) result |= 16;
    if (!(b & GPIO_PIN25)) result |= 32;
    return result;
}

// Motor control

void stop(void)
{
    GPIO_clearPins(GPIOB, EN);

    Timers_setCCRValue(TIMG8, TIMER_CCR_CCR0, 0);
    Timers_setCCRValue(TIMG8, TIMER_CCR_CCR1, 0);

    pwmL = 0;
    pwmR = 0;
}

void motors(int left, int right)
{
    NVIC_DisableIRQ(TIMG6_INT_IRQn);

    bool backing = state == BACKUP &&
                   left <= 0 && right <= 0;

    // Block movement on contact unless the car is backing up.
    if (fault || state == WAIT || state == BRAKE || (!backing && (hit || bumpers()))) {
        if (!backing)
            hit |= bumpers();

        GPIO_clearPins(GPIOB, EN);

        NVIC_EnableIRQ(TIMG6_INT_IRQn);
        return;
    }

    // Motor direction: low = forward, high = reverse
    if (left < 0) {
        GPIO_setPins(GPIOB, GPIO_PIN8);
        left = -left;
    } else {
        GPIO_clearPins(GPIOB, GPIO_PIN8);
    }

    if (right < 0) {
        GPIO_setPins(GPIOB, GPIO_PIN0);
        right = -right;
    } else {
        GPIO_clearPins(GPIOB, GPIO_PIN0);
    }

    left = clamp(left, 0, MAX_PWM);
    right = clamp(right, 0, MAX_PWM);

    Timers_setCCRValue(TIMG8, TIMER_CCR_CCR1, left);

    Timers_setCCRValue(TIMG8, TIMER_CCR_CCR0, right);

    if (left)
        GPIO_setPins(GPIOB, GPIO_PIN15);
    else
        GPIO_clearPins(GPIOB, GPIO_PIN15);

    if (right)
        GPIO_setPins(GPIOB, GPIO_PIN16);
    else
        GPIO_clearPins(GPIOB, GPIO_PIN16);

    NVIC_EnableIRQ(TIMG6_INT_IRQn);
}

// Move a set number of encoder counts (1 = forward, -1 = reverse).

bool moveCounts(uint32_t target, int leftDir, int rightDir, int speed)
{
    uint32_t dl = encL - startL;
    uint32_t dr = encR - startR;

    if (dl >= target && dr >= target) {
        stop();
        return true;
    }

    int correction = clamp(((int)dl - (int)dr) * 2, -30, 30);

    int left = speed - correction;
    int right = speed + correction;

    if (dl >= target)
        left = 0;

    if (dr >= target)
        right = 0;

    motors(leftDir * left, rightDir * right);
    return false;
}

// Collision recovery

void recover(void)
{
    // Reset attempts after at least 180 counts of normal driving.
    if (state == CRUISE && travel() >= 180)
        attempts = 0;

    stop();

    attempts++;

    if (attempts > MAX_ATTEMPTS) {
        fault = true;
        return;
    }
    hit = 0;
    enterState(BRAKE);
    LED(GPIO_PIN26);
}

// Autonomous navigation

void navigate(void)
{
    uint32_t elapsed = ticks - stateTime;

    if (state == CRUISE) {
        // Increase the left bias as the car travels.
        int bias = clamp(LEFT_BIAS_MIN + travel() / 12, LEFT_BIAS_MIN, LEFT_BIAS_MAX);

        int targetL = BASE_PWM - bias;
        int targetR = BASE_PWM + bias;

        pwmL = ramp(pwmL, targetL);
        pwmR = ramp(pwmR, targetR);

        motors(pwmL, pwmR);

        // Stop if either wheel appears stalled.
        if (ticks - stallTime >= 120) {
            if (encL - stallL < 5 || encR - stallR < 5) {
                fault = true;
                stop();
                return;
            }

            stallL = encL;
            stallR = encR;
            stallTime = ticks;
        }

        // Stop if the car goes too long without a hit.
        if (elapsed > FREE_TIMEOUT) {
            fault = true;
            stop();
        }
        LED(GPIO_PIN27);
    } else if (state == BRAKE) {
        stop();

        if (elapsed >= BRAKE_TIME) {
            enterState(BACKUP);
        }
    } else if (state == BACKUP) {
        // Back up farther on each retry.
        uint32_t target =
            BACKUP_TICKS + 40 * (attempts - 1);

        if (moveCounts(target, -1, -1, REVERSE_PWM)) {
            if (bumpers()) {
                fault = true;
                return;
            }
            hit = 0;
            enterState(TURN_AWAY);
            LED(GPIO_PIN22);
        } else if (elapsed > MOVE_TIMEOUT) {
            fault = true;
            stop();
        }
    } else if (state == TURN_AWAY) {
        // Brief pause before changing direction.
        if (elapsed < BRAKE_TIME)
            return;

        // Turn farther on each retry.
        uint32_t target =
            TURN_TICKS + 25 * (attempts - 1);

        // Left wheel forward, right wheel reverse.
        if (moveCounts(target, 1, -1, TURN_PWM)) {
            enterState(CLEAR);
        } else if (elapsed > MOVE_TIMEOUT) {
            fault = true;
            stop();
        }
    } else if (state == CLEAR) {
        if (elapsed < BRAKE_TIME)
            return;

        // Drive away before curving left again.
        if (moveCounts(CLEAR_TICKS, 1, 1, CLEAR_PWM)) {
            enterState(CRUISE);
            LED(GPIO_PIN27);
        } else if (elapsed > MOVE_TIMEOUT) {
            fault = true;
            stop();
        }
    }
}

// GPIO initialization

void GPIOInit(void)
{
    GPIO_initDigitalOutput(GPIOB, EN | DIR | LEDS);

    GPIO_clearPins(GPIOB, EN | DIR | LEDS);

    // Right motor PWM
    GPIO_initPeripheralFunction(GPIOB, GPIO_PIN6, GPIO_PB6_PF_TIMG8_C0);

    // Left motor PWM
    GPIO_initPeripheralFunction(GPIOB, GPIO_PIN7, GPIO_PB7_PF_TIMG8_C1);

    // Left encoder
    GPIO_initPeripheralFunction(GPIOB, GPIO_PIN10, GPIO_PB10_PF_TIMG0_C0);

    // Right encoder
    GPIO_initPeripheralFunction(GPIOB, GPIO_PIN11, GPIO_PB11_PF_TIMG0_C1);

    // Active-low bumpers
    GPIO_initDigitalInput(GPIOA, BUMP_A);

    GPIO_setInternalResistor(GPIOA, BUMP_A, GPIO_PULL_UP);

    GPIO_initDigitalInput(GPIOB, BUMP_B);

    GPIO_setInternalResistor(GPIOB, BUMP_B, GPIO_PULL_UP);
}

// Timer initialization

void timerInit(void)
{
    Timers_TimerConfig t = {0};
    Timers_CompareConfig c = {0};
    Timers_CaptureConfig e = {0};

    // TIMG8: Motor PWM
    t.mode = TIMER_MODE_PERIODIC_UP;
    t.clksrc = TIMER_CLOCK_BUSCLK;
    t.clkdivratio = TIMER_CLOCK_DIVIDE_1;
    t.clkprescale = 0;
    t.period = PWM_PERIOD - 1;

    Timers_initTimer(TIMG8, &t);

    c.ccrn = TIMER_CCR_CCR0 |
             TIMER_CCR_CCR1;

    c.action =
        TIMER_CCR_ACTION_ZERO_SET |
        TIMER_CCR_ACTION_UPCOMPARE_CLEAR;

    c.value = 0;
    c.invertOutput = 0;

    Timers_initCompare(TIMG8, &c);

    // TIMG0: Wheel encoders
    t.period = 65535;

    Timers_initTimer(TIMG0, &t);

    e.ccrn = TIMER_CCR_CCR0 |
             TIMER_CCR_CCR1;

    e.inputSel = TIMER_CCR_INPUT_CCPn;
    e.edge = TIMER_CCR_EDGE_RISE;
    e.invertInput = 0;

    Timers_initCapture(TIMG0, &e);

    Timers_enableInterrupt(TIMG0, TIMER_INTSRC_CCR0_UP | TIMER_INTSRC_CCR1_UP);

    NVIC_EnableIRQ(TIMG0_INT_IRQn);

    // TIMG6: 10 ms control timer
    t.mode = TIMER_MODE_PERIODIC_DOWN;
    t.clkdivratio = TIMER_CLOCK_DIVIDE_8;
    t.clkprescale = 3;
    t.period = 9999;

    Timers_initTimer(TIMG6, &t);

    Timers_enableInterrupt(TIMG6, TIMER_INTSRC_ZERO);

    NVIC_EnableIRQ(TIMG6_INT_IRQn);

    Timers_startTimer(TIMG8);
    Timers_startTimer(TIMG0);
    Timers_startTimer(TIMG6);
}

// Safe stop

void halt(void)
{
    stop();

    state = WAIT;
    LED(GPIO_PIN26);

    printf("SAFETY STOP\r\n");

    printf("B=%02X L=%lu R=%lu\r\n", (unsigned)bumpers(), (unsigned long)encL, (unsigned long)encR);

    printf("RESET TO RESTART\r\n");

    while (1) {}
}

// Main

int main(void)
{
    sysInit();

    GPIOInit();
    timerInit();

    __enable_irq();

    stop();
    LED(GPIO_PIN26);

    delay_cycles(32000000);

    printf("\r\nBUMPER WALL FOLLOWER\r\n");
    printf("NO ULTRASONIC OR COMPASS\r\n");

    // Verify control timer operation.
    uint32_t test = ticks;

    delay_cycles(3200000);

    if (ticks == test)
        halt();

    // Hardware diagnostic mode.
    if (MODE == 1) {
        while (1) {
            printf("B=%02X L=%lu R=%lu\r\n",
                   (unsigned)bumpers(),
                   (unsigned long)encL,
                   (unsigned long)encR);

            delay_cycles(6400000);
        }
    }

    // Wait for clean bumper press.
    printf("PRESS ANY BUMPER TO START\r\n");

    while (bumpers()) {
        delay_cycles(320000);
    }

    while (!bumpers()) {
        delay_cycles(320000);
    }
    LED(GPIO_PIN22);

    // Wait until bumper is released.
    do {
        while (bumpers()) {
            delay_cycles(320000);
        }

        delay_cycles(3200000);
    } while (bumpers());

    // Two seconds to move hands away.
    delay_cycles(64000000);

    fault = false;
    hit = 0;
    attempts = 0;

    heartbeat = ticks;
    controlTime = ticks;
    enterState(CRUISE);
    LED(GPIO_PIN27);

    while (!fault) {
        heartbeat = ticks;

        // Immediately recover after contact.
        if (state != BRAKE && state != BACKUP && (hit || bumpers())) {
            recover();
        }

        if (fault)
            break;

        // Update movement every 20 ms.
        if (ticks - controlTime >= CONTROL_TIME) {
            controlTime = ticks;
            navigate();
        }
    }

    halt();
    return 0;
}

// Encoder interrupt

void TIMG0_IRQHandler(void)
{
    uint32_t flags =
        Timers_getPendingInterrupts(TIMG0);

    if (flags & TIMER_INTSRC_CCR0_UP) {
        Timers_clearInterrupt(TIMG0, TIMER_INTSRC_CCR0_UP);
        encL++;
    }

    if (flags & TIMER_INTSRC_CCR1_UP) {
        Timers_clearInterrupt(TIMG0, TIMER_INTSRC_CCR1_UP);
        encR++;
    }
}

// Safety interrupt

void TIMG6_IRQHandler(void)
{
    if (Timers_getPendingInterrupts(TIMG6) & TIMER_INTSRC_ZERO) {
        Timers_clearInterrupt(TIMG6, TIMER_INTSRC_ZERO);

        ticks++;

        // Cut motor power on contact.
        if (state != WAIT && state != BACKUP && state != BRAKE) {
            uint8_t b = bumpers();

            if (b) {
                hit |= b;

                GPIO_clearPins(GPIOB, EN);
            }
        }

        // Stop if the main loop stalls.
        if (state != WAIT && ticks - heartbeat > 30) {
            fault = true;

            GPIO_clearPins(GPIOB, EN);
        }
    }
}
