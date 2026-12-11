/**
 * @file main.c
 *
 * @brief Main source code for the Line_Follower program.
 *
 * This file contains the main entry point for the Line_Follower program.
 * The main controller demonstrates a Line Follower robot without using an advanced algorithm.
 *
 * It interfaces the following peripherals using GPIO to demonstrate line following:
 *  - 8-Channel QTRX Sensor Array module
 *
 * Timers are used in this lab:
 *  - SysTick:  Used to generate periodic interrupts at a specified rate (1 kHz)
 *  - Timer A0: Used to generate PWM signals that will be used to drive the DC motors
 *  - Timer A1: Used to generate periodic interrupts at a specified rate (1 kHz)
 *
 * @note For more information regarding the 8-Channel QTRX Sensor Array module,
 * refer to the product page: https://www.pololu.com/product/3672
 *
 * @author Napat Sungkamee
 *
 */

#include "msp.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/Timer_A1_Interrupt.h"
#include "inc/SysTick_Interrupt.h"
#include "inc/Reflectance_Sensor.h"

// Initialize constant PWM duty cycle values for the motors
#define speed 2500

// Initialize constant turn times in milliseconds
#define PIVOT_90_MS     967
#define PIVOT_180_MS    1935
#define LOOKAHEAD_MS    131
#define CREEP_MS        218

// Initialize a global variable for Timer A1 to keep track of elapsed time in milliseconds
static uint32_t Timer_A1_ms_elapsed = 0;

// Initialize a global variable to count dead end readings in a row
static uint8_t White_Readings = 0;

typedef enum
{
    CENTER                = 0b00011000,
    SLIGHT_LEFT_CENTER    = 0b00011100,
    SLIGHT_RIGHT_CENTER   = 0b00111000,
    FAR_LEFT              = 0b00000001,
    FAR_RIGHT             = 0b10000000,
    LEFT_TURN             = 0b11111000,
    RIGHT_TURN            = 0b00011111,
    T_INTERSECTION        = 0b11111111,
    DEAD_END              = 0b00000000
} Line_Position;

/**
 * @brief This function sets the LEDs and drives the motors based on the line position.
 *
 * @param reflectance_sensor_data The 8-bit value read from the reflectance sensor.
 *
 * @return None
 */
void Detect_Line_Position(uint8_t reflectance_sensor_data)
{
    uint8_t second_reading;

    // Black on the far left, center, and far right is the T-intersection
    if ((reflectance_sensor_data & 0xC0) && (reflectance_sensor_data & 0x18) && (reflectance_sensor_data & 0x03))
    {
        reflectance_sensor_data = T_INTERSECTION;
    }
    else if (reflectance_sensor_data != DEAD_END)
    {
        White_Readings = 0;
    }

    switch(reflectance_sensor_data) {
    case CENTER:
    case 0b00111100: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_GREEN);
            Motor_Forward(speed,speed);
            break;
        }
    case SLIGHT_LEFT_CENTER:
    case 0b00001000:
    case 0b00001100:
    case 0b00011110: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_YELLOW);
            Motor_Forward(speed,speed*3/4);
            break;
        }
    case SLIGHT_RIGHT_CENTER:
    case 0b00010000:
    case 0b00110000:
    case 0b01111000: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_PINK);
            Motor_Forward(speed*3/4,speed);
            break;
        }
    case FAR_LEFT:
    case 0b00001110:
    case 0b00000100:
    case 0b00000110:
    case 0b00000111:
    case 0b00000010:
    case 0b00000011:
    case 0b00001111: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_WHITE);
            Motor_Forward(speed,speed/2);
            break;
        }
    case FAR_RIGHT:
    case 0b01110000:
    case 0b00100000:
    case 0b01100000:
    case 0b11100000:
    case 0b01000000:
    case 0b11000000:
    case 0b11110000: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_SKY_BLUE);
            Motor_Forward(speed/2,speed);
            break;
        }
    case LEFT_TURN:
    case 0b11111100: {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_WHITE);
            // Move forward and read again to check for the T-intersection
            Motor_Forward(speed,speed);
            Clock_Delay1ms(LOOKAHEAD_MS);
            second_reading = reflectance_sensor_data | Reflectance_Sensor_Read(1000);
            if ((second_reading & 0xC0) && (second_reading & 0x18) && (second_reading & 0x03))
            {
                LED1_Output(RED_LED_OFF);
                LED2_Output(RGB_LED_BLUE);
                Motor_Left(speed,speed);
                Clock_Delay1ms(PIVOT_180_MS);
                break;
            }
            Clock_Delay1ms(CREEP_MS);
            Motor_Left(speed,speed);
            Clock_Delay1ms(PIVOT_90_MS);
            break;
        }
    case RIGHT_TURN:
    case 0b00111111: {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_SKY_BLUE);
            // Move forward and read again to check for the T-intersection
            Motor_Forward(speed,speed);
            Clock_Delay1ms(LOOKAHEAD_MS);
            second_reading = reflectance_sensor_data | Reflectance_Sensor_Read(1000);
            if ((second_reading & 0xC0) && (second_reading & 0x18) && (second_reading & 0x03))
            {
                LED1_Output(RED_LED_OFF);
                LED2_Output(RGB_LED_BLUE);
                Motor_Left(speed,speed);
                Clock_Delay1ms(PIVOT_180_MS);
                break;
            }
            Clock_Delay1ms(CREEP_MS);
            Motor_Right(speed,speed);
            Clock_Delay1ms(PIVOT_90_MS);
            break;
        }
    case T_INTERSECTION: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_BLUE);
            Motor_Left(speed,speed);
            Clock_Delay1ms(PIVOT_180_MS);
            break;
        }
    case DEAD_END: {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_RED);
            // Stop after 3 dead end readings in a row
            White_Readings++;
            if (White_Readings >= 3)
            {
                White_Readings = 0;
                Motor_Stop();
            }
            break;
        }
    default: {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_RED);
        }

    }
}

/**
 * @brief User-defined function executed by Timer A1 using a periodic interrupt.
 *
 * @param None
 *
 * @return None
 */
void Timer_A1_Periodic_Task(void)
{
    // Increment Timer_A1_ms_elapsed by 1 every time the Timer A1 periodic interrupt occurs
    Timer_A1_ms_elapsed++;

    // Start the process of reading the reflectance sensor array every 10 ms (i.e. 10, 20, 30, ...)
    if ((Timer_A1_ms_elapsed % 10) == 0)
    {
        Reflectance_Sensor_Start();
    }

    // Finish reading the reflectance sensor sensor array after 1 ms (i.e. 11, 21, 31, ...)
    if ((Timer_A1_ms_elapsed % 10) == 1)
    {
        uint8_t Reflectance_Sensor_Data = Reflectance_Sensor_End();
        Detect_Line_Position(Reflectance_Sensor_Data);
    }
}

int main(void)
{
    // Ensure that interrupts are disabled during initialization
    DisableInterrupts();

    // Initialize the 48 MHz Clock
    Clock_Init48MHz();

    // Initialize the built-in red LED and the RGB LED on the MSP432 microcontroller
    LED1_Init();
    LED2_Init();

    // Initialize the EUSCI_A0_UART module
    EUSCI_A0_UART_Init_Printf();

    // Initialize the 8-Channel QTRX Reflectance Sensor Array module
    Reflectance_Sensor_Init();

    // Initialize the SysTick timer to generate periodic interrupts every 1 ms
    SysTick_Interrupt_Init(SYSTICK_INT_NUM_CLK_CYCLES, SYSTICK_INT_PRIORITY);

    // Initialize Timer A1 periodic interrupts every 1 ms
    Timer_A1_Interrupt_Init(&Timer_A1_Periodic_Task, TIMER_A1_INT_CCR0_VALUE);
    // Enable the interrupts used by the modules
    EnableInterrupts();

    Motor_Init();

    while(1)
    {

    }
}
