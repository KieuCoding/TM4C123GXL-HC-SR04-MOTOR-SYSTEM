#include "TM4C123GH6PM.h"
#include <stdint.h>

// --- SYSTEM CLOCK CONTROL REGISTER ---
#define SYSCTL_RCGCGPIO_R  (*((volatile uint32_t *)0x400FE608))

// --- PORT A REGISTERS (Actuators: Motor & LED) ---
#define GPIO_PORTA_DATA_R  (*((volatile uint32_t *)0x400043FC)) 
#define GPIO_PORTA_DIR_R   (*((volatile uint32_t *)0x40004400))
#define GPIO_PORTA_DEN_R   (*((volatile uint32_t *)0x4000451C))

// --- PORT B REGISTERS (5V-Tolerant Sensor Pins) ---
#define GPIO_PORTB_DATA_R  (*((volatile uint32_t *)0x400053FC))
#define GPIO_PORTB_DIR_R   (*((volatile uint32_t *)0x40005400))
#define GPIO_PORTB_DEN_R   (*((volatile uint32_t *)0x4000551C))

// Port A Bitmasks
#define PIN_IN1  (1 << 2)  // PA2 -> L298N IN1
#define PIN_IN2  (1 << 3)  // PA3 -> L298N IN2
#define PIN_ENA  (1 << 4)  // PA4 -> L298N ENA (Outer Pin)
#define PIN_LED  (1 << 5)  // PA5 -> Red LED via 1k Ohm resistor

// Port B Bitmasks
#define PIN_TRIG (1 << 6)  // PB6 -> HC-SR04 Trig
#define PIN_ECHO (1 << 7)  // PB7 -> HC-SR04 Echo (Direct 5V-Safe)

// Bare-metal delay calculation function
void delay_us(uint32_t us) {
    volatile uint32_t count = (us * 16) / 3;
    while (count > 0) {
        count--;
    }
}

// Actuator Functions (Motor & LED Control)
void init_actuators(void) {
    GPIO_PORTA_DIR_R |= (PIN_IN1 | PIN_IN2 | PIN_ENA | PIN_LED); // Set as outputs
    GPIO_PORTA_DEN_R |= (PIN_IN1 | PIN_IN2 | PIN_ENA | PIN_LED); // Digitally enable
    
    // Default system state to safe idle / completely off
    GPIO_PORTA_DATA_R &= ~(PIN_IN1 | PIN_IN2 | PIN_ENA | PIN_LED); 
}

void start_automation(void) {
    GPIO_PORTA_DATA_R |= PIN_LED;                  // Light up breadboard Red LED
    GPIO_PORTA_DATA_R |= PIN_IN1;                  // Set IN1 High
    GPIO_PORTA_DATA_R &= ~PIN_IN2;                 // Set IN2 Low
    GPIO_PORTA_DATA_R |= PIN_ENA;                  // Pull speed enable pin High
}

void stop_automation(void) {
    GPIO_PORTA_DATA_R &= ~PIN_LED;                 // Turn off Red LED
    GPIO_PORTA_DATA_R &= ~(PIN_IN1 | PIN_IN2 | PIN_ENA); // Brake: drop all motor lines Low
}

// Sensor Functions
void init_sensor(void) {
    GPIO_PORTB_DIR_R |= PIN_TRIG;   // Trig is an output
    GPIO_PORTB_DIR_R &= ~PIN_ECHO;  // Echo is an input
    GPIO_PORTB_DEN_R |= (PIN_TRIG | PIN_ECHO);
    
    GPIO_PORTB_DATA_R &= ~PIN_TRIG; // Force trigger low to start
}

float get_distance_cm(void) {
    uint32_t pulseDuration = 0;
    uint32_t timeout;

    // 1. Fire a precise 10-microsecond high logic trigger pulse
    GPIO_PORTB_DATA_R |= PIN_TRIG;
    delay_us(10); 
    GPIO_PORTB_DATA_R &= ~PIN_TRIG;

    // 2. Timeout window ensures code won't freeze up if hardware fails
    timeout = 500000;
    while ((GPIO_PORTB_DATA_R & PIN_ECHO) == 0) {
        if (--timeout == 0) return -1.0f; 
    }

    // 3. Track pulse duration while Echo stays high
    while (GPIO_PORTB_DATA_R & PIN_ECHO) {
        pulseDuration++;
        delay_us(1); 
    }

    // 4. Return physical distance mapped to centimeters
    return (float)pulseDuration * 0.017f; 
}

int main(void) {
    // Enable system peripheral clocks for both Port A (0x01) and Port B (0x02)
    SYSCTL_RCGCGPIO_R |= 0x03;
    
    // Safe pipeline delay execution
    volatile uint32_t stableDelay = SYSCTL_RCGCGPIO_R; 

    // Setup hardware functional baselines
    init_actuators();
    init_sensor();

    // 3 inches mathematically scaled to centimeters (3 * 2.54 = 7.62)
    const float DETECTION_THRESHOLD_CM = 7.62f;

    while (1) {
        float currentDistance = get_distance_cm();

        // Proximity Evaluation & Branch Execution
        if (currentDistance > 0.0f && currentDistance <= DETECTION_THRESHOLD_CM) {
            start_automation(); // Object is within 3 inches: LED On, Motor Moves
        } else {
            stop_automation();  // Clear range or error scenario: System Idles
        }

        // 60-millisecond sensor cool-down cycle loop
        delay_us(60000); 
    }
    
    return 0; 
}
