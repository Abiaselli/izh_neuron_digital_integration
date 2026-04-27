#include <wiringPi.h>
#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <errno.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>


/*
  BCM (Broadcom, raw) GPIO numbering because we use wiringPiSetupGpio() (not wiringPiSetup()) [which uses its own numbering scheme]
 
  REQ_PIN  = input from neuron, active-low
  ACK_PIN  = output to neuron, active-high
  TEST0_PIN = optional test probe pin, high while ACK is high
 */
#define REQ_PIN   17
#define ACK_PIN   27
#define TEST0_PIN 22

static volatile int keep_running = 1;
static volatile int busy = 0;
static volatile unsigned int event_count = 0;

/*
Counter since last accepted spike
Reset to 0 on spike
 */
static volatile unsigned int since_last_spike_us = 1000000;
static volatile int timer_thread_running = 1;

/* Timing parameters, set to seconds for exhibition purposes */
static unsigned int td_us = 200;         /* delay from REQ falling edge to ACK rising edge */
static unsigned int tw_us = 2000000;         /* ACK high pulse width */
static unsigned int min_rearm_us = 2500000;   /* ignore repeated edges within this window */

static void handle_sigint(int sig)
{
    (void)sig;
    keep_running = 0;
}

static void *spike_timer_thread(void *arg)
{
    (void)arg;

    const unsigned int tick_us = 10;

    while (timer_thread_running) {
        usleep(tick_us);

        if (since_last_spike_us < (min_rearm_us + tick_us)) {
            since_last_spike_us += tick_us;
        } else {
            since_last_spike_us = min_rearm_us + tick_us;
        }
    }

    return NULL;
}

/*
Interrupt callback for REQ falling edge
Runs in wiringPi's ISR thread
 */
static void req_falling_isr(void)
{
    if (busy) {
        return;
    } // Rejects overlapping commands

    if (since_last_spike_us < min_rearm_us) {
        return;
    } // sets a software delay rate higher than the circuit delay

    busy = 1;
    since_last_spike_us = 0;
    event_count++;

    // wait td_us after REQ fall
    if (td_us > 0) {
        delayMicroseconds(td_us);
    }

    // ACK high signal with optional test pin away from circuit
    digitalWrite(TEST0_PIN, HIGH);
    digitalWrite(ACK_PIN, HIGH);

    // hold ACK high for tw_us microseconds
    if (tw_us > 0) {
        delayMicroseconds(tw_us);
    }

    // Reset ACK to low along with test pin
    digitalWrite(ACK_PIN, LOW);
    digitalWrite(TEST0_PIN, LOW);

    busy = 0;
}

int main(int argc, char *argv[])
{
    /*
      Optional command-line arguments:
        Delay from REQ falling edge to ACK rising edge (td_us), ACK pulse width (tw_us), and minimum rearm delay (min_rearm_us).
        argv[1] = td_us
        argv[2] = tw_us
        argv[3] = min_rearm_us
     
      Example:
        ./ack_req_wiringpi 200 200 20
    */
    if (argc >= 2) {
        td_us = (unsigned int)strtoul(argv[1], NULL, 10);
    }
    if (argc >= 3) {
        tw_us = (unsigned int)strtoul(argv[2], NULL, 10);
    }
    if (argc >= 4) {
        min_rearm_us = (unsigned int)strtoul(argv[3], NULL, 10);
    }

    signal(SIGINT, handle_sigint);
    setvbuf(stdout, NULL, _IOLBF, 0);

    if (wiringPiSetupGpio() == -1) {
        fprintf(stderr, "wiringPiSetupGpio() failed: %s\n", strerror(errno));
        return 1;
    }

    // GPIO Setup
    // REQ input with pull-up resistor because it is active low
    pinMode(REQ_PIN, INPUT);
    pullUpDnControl(REQ_PIN, PUD_UP);

    // ACK set to output, idles low
    pinMode(ACK_PIN, OUTPUT);
    digitalWrite(ACK_PIN, LOW);

    // Test pin for optional probe on second breadboard
    pinMode(TEST0_PIN, OUTPUT);
    digitalWrite(TEST0_PIN, LOW);

    piHiPri(50);

    pthread_t timer_tid;
    if (pthread_create(&timer_tid, NULL, spike_timer_thread, NULL) != 0) {
        perror("pthread_create");
        return 1;
    }

    if (wiringPiISR(REQ_PIN, INT_EDGE_FALLING, &req_falling_isr) < 0) {
        fprintf(stderr, "wiringPiISR() failed: %s\n", strerror(errno));
        timer_thread_running = 0;
        pthread_join(timer_tid, NULL);
        return 1;
    } // this function call is non-blocking, the main thread continues while the ISR runs in a separate thread
    // wiringPIISR has a developer note, it is for a different function and can be ignored

    printf("Watching REQ on GPIO%d, sending ACK on GPIO%d, TEST0 on GPIO%d\n",
           REQ_PIN, ACK_PIN, TEST0_PIN);
    printf("td_us=%u, tw_us=%u, min_rearm_us=%u\n",
           td_us, tw_us, min_rearm_us);
    printf("Press Ctrl+C to stop.\n");

    unsigned int prev_count = 0;

    while (keep_running) {
        delay(1000);

        unsigned int count = event_count;
        unsigned int delta_count = count - prev_count;

        printf("REQ events total=%u, last 1s=%u, busy=%d, since_last_spike_us=%u\n",
               count, delta_count, busy, since_last_spike_us);

        prev_count = count;
    }

    timer_thread_running = 0;
    pthread_join(timer_tid, NULL);

    digitalWrite(ACK_PIN, LOW);
    digitalWrite(TEST0_PIN, LOW);

    printf("Stopped. Total REQ events=%u\n", event_count);
    return 0;
}