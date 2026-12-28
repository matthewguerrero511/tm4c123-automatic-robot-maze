//*****************************************************************************
//
// uart_echo.c - Example for reading data from and writing data to the UART in
//               an interrupt driven fashion.
//
// Copyright (c) 2012-2017 Texas Instruments Incorporated.  All rights reserved.
// Software License Agreement
//
// Texas Instruments (TI) is supplying this software for use solely and
// exclusively on TI's microcontroller products. The software is owned by
// TI and/or its suppliers, and is protected under applicable copyright
// laws. You may not combine this software with "viral" open-source
// software in order to form a larger program.
//
// THIS SOFTWARE IS PROVIDED "AS IS" AND WITH ALL FAULTS.
// NO WARRANTIES, WHETHER EXPRESS, IMPLIED OR STATUTORY, INCLUDING, BUT
// NOT LIMITED TO, IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE APPLY TO THIS SOFTWARE. TI SHALL NOT, UNDER ANY
// CIRCUMSTANCES, BE LIABLE FOR SPECIAL, INCIDENTAL, OR CONSEQUENTIAL
// DAMAGES, FOR ANY REASON WHATSOEVER.
//
// This is part of revision 2.1.4.178 of the EK-TM4C123GXL Firmware Package.
//
//*****************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "driverlib/debug.h"
#include "driverlib/fpu.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/sysctl.h"
#include "driverlib/uart.h"
#include "driverlib/pwm.h"
#include "driverlib/adc.h"
#include "driverlib/timer.h"

//*****************************************************************************
//
//! \addtogroup example_list
//! <h1>UART Echo (uart_echo)</h1>
//!
//! This example application utilizes the UART to echo text.  The first UART
//! (connected to the USB debug virtual serial port on the evaluation board)
//! will be configured in 115,200 baud, 8-n-1 mode.  All characters received on
//! the UART are transmitted back to the UART.
//
//*****************************************************************************

#define RED_LED   GPIO_PIN_1
#define BLUE_LED  GPIO_PIN_2
#define GREEN_LED GPIO_PIN_3

// volatile int count = 0;  // count for commands
// volatile int flag = 0; // flag for command volatile so compiler gets updated status
// volatile int UTurn_status = 0; //flag for uturn, 0 = not uturning, 1 = currently uturning
//*****************************************************************************
//
// The error routine that is called if the driver library encounters an error.
//
//*****************************************************************************
#ifdef DEBUG
void
__error__(char *pcFilename, uint32_t ui32Line)
{
}
#endif


// Initialization Functions for Peripherals
void uart0_init(void);
void led_init(void);
void uart1_init(void);
void pwm_init(void);
void adc_init(void);
void timer_init(void);

// Send a message to the terminal
void UARTMessage(void);

// Interrupt Handlers
void UART0IntHandler(void);
void UART1IntHandler(void);
void ADC0IntHandler(void);
void Timer0IntHandler(void);
void ADC1IntHandler(void);

// Start robot
void start(void);

void PID(void);
void RightTurn(void);
void UTurn(void);

// Compare functions to lookuptable
void compareFunctions(void);

typedef struct{
	char cmd[4];
	void (*function)(void);
} lookup;

lookup const table[] = {{"SRT", start}};
char command[4];               // temporary variable to store 3 letter cmds entered from terminal
volatile int numFunctions = 1; // number of functions in lookup table
volatile float frontDistance;      // left distance sensor
volatile float rightDistance;      // right distance sensor
volatile float sumError = 0;
volatile float prevError = 0;
float targetDistance = 10.00;
volatile float leftDuty;           // duty cycle left motor
volatile float rightDuty;          // duty cycle right motor
volatile uint32_t pulseWidthLeft;  // pulse width left motor
volatile uint32_t pulseWidthRight; // pulse width right motor
volatile int count = 0;  // count for commands
volatile int flag = 0;
volatile bool UTurn_status; //flag for uturn, 0 = not uturning, 1 = currently uturning

//*****************************************************************************
//
// MAIN
//
//*****************************************************************************
int main(void)
{
    // Set the clocking to run directly from the crystal.
    ROM_SysCtlClockSet(SYSCTL_SYSDIV_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);
    FPUEnable();
    FPULazyStackingEnable();

    // Configure UART0
    uart0_init();

    // Configure UART1
    uart1_init();

    // Configure LEDs
    led_init();

    // Configure PWM
    pwm_init();

    // Configure ADC
    adc_init();

    // Configure Timer
    timer_init();
    // Send Message to Console
	UARTMessage();

	UTurn_status = false;
	while(1){
		 if(flag == 1){
		    compareFunctions();
		    flag = 0;
		 }
	}
}
//*****************************************************************************
//
// END OF MAIN
//
//*****************************************************************************


// Setup UART0 for TeraTerm communication
void uart0_init(void) {

	// Enable UART Peripherals
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);

	// Configure alternate function of Pins for UART
	GPIOPinConfigure(GPIO_PA0_U0RX);
	GPIOPinConfigure(GPIO_PA1_U0TX);

	// Configure PORTA Pin 1 (TX) as a GPIO output
	GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, GPIO_PIN_1);

	// Configure PORTA Pin 1,0 for use by UART Peripheral
	GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

	// Set config of UART System clock, 115200 Baud Rate, 8 bits, 1 stop bit, no parity
	ROM_UARTConfigSetExpClk(UART0_BASE, SysCtlClockGet(), 115200,
			(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
					UART_CONFIG_PAR_NONE));

	// Enable UART interrupt
	ROM_IntEnable(INT_UART0);
	ROM_UARTIntEnable(UART0_BASE, UART_INT_RX | UART_INT_RT);
}

// LED Initialization and Setup
void led_init(void) {

	// Enable PORTF Peripheral For GPIO (LEDs on PORTF)
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF); // Set up PORTF for LEDs

	// Configures PORTF Pins 1,2,3 as outputs for RGB LEDs
	GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED);

}

// UART1 Setup for Bluetooth Module
void uart1_init(void) {

	// Enable UART1 Peripherals
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);

	// Configure alternate function of Pins for UART
	GPIOPinConfigure(GPIO_PB0_U1RX);
	GPIOPinConfigure(GPIO_PB1_U1TX);

	// Configure PORTB Pin 1 (TX) as a GPIO output
	GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_1);

	// Configure PORTB Pin 1,0 for use by UART Peripheral
	GPIOPinTypeUART(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);

	// Set config of UART System clock, 9600 Baud Rate, 8 bits, 1 stop bit, no parity
	ROM_UARTConfigSetExpClk(UART1_BASE, SysCtlClockGet(), 9600,
			(UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
					UART_CONFIG_PAR_NONE));

	// Enable UART interrupt
	ROM_IntEnable(INT_UART1);
	ROM_UARTIntEnable(UART1_BASE, UART_INT_RX | UART_INT_RT);
}

// ADC0 setup
void adc_init(void) {
	// Enable GPIOE and ADC0 and ADC1 Peripherals
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE)){}

	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0)){}

	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC1);
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC1)){}

	// Use Pin 3 PE3 corresponding to AIN0
	GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);
	// Use Pin 2 PE2 corresponding to AIN1
	GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_2);

	// Disable sequencer 1 before configuring and then enabling it
	ADCSequenceDisable(ADC0_BASE, 1);
	ADCSequenceDisable(ADC1_BASE, 2); // Use Sequence 2 for ADC1a

	// Configure the trigger source and sample priority Use processor as ADC trigger
	ADCSequenceConfigure(ADC0_BASE, 1, ADC_TRIGGER_PROCESSOR, 0);
	ADCSequenceConfigure(ADC1_BASE, 2, ADC_TRIGGER_PROCESSOR, 1);

	// Configure Step ADC0, Sequencer 1, Step 0, 1, 2, 3 Channel 0
	ADCSequenceStepConfigure(ADC0_BASE, 1, 0, ADC_CTL_CH0);
	ADCSequenceStepConfigure(ADC0_BASE, 1, 1, ADC_CTL_CH0);
	ADCSequenceStepConfigure(ADC0_BASE, 1, 2, ADC_CTL_CH0);
	ADCSequenceStepConfigure(ADC0_BASE, 1, 3, ADC_CTL_CH0 | ADC_CTL_IE | ADC_CTL_END); // Interrupt Enable And Sequence End ONLY ON LAST ONE


	ADCSequenceStepConfigure(ADC1_BASE, 2, 0, ADC_CTL_CH1);
	ADCSequenceStepConfigure(ADC1_BASE, 2, 1, ADC_CTL_CH1);
	ADCSequenceStepConfigure(ADC1_BASE, 2, 2, ADC_CTL_CH1);
	ADCSequenceStepConfigure(ADC1_BASE, 2, 3, ADC_CTL_CH1 | ADC_CTL_IE | ADC_CTL_END);


	// Enable Sequencer 1
	ADCSequenceEnable(ADC0_BASE, 1);
	ADCSequenceEnable(ADC1_BASE, 2);

	// Clear any existing interrupts
	ADCIntClear(ADC0_BASE, 1);
	ADCIntClear(ADC1_BASE, 2);
	// Enable Interrupts for ADC0 Sequence 1
	ADCIntEnable(ADC0_BASE, 1);
	ROM_IntEnable(INT_ADC0SS1);

	ADCIntEnable(ADC1_BASE, 2);
	ROM_IntEnable(INT_ADC1SS2);
	// Enable
	IntMasterEnable();
}

void pwm_init(void) {
	// Enable PWM Module 1 and GPIO on Port F and Port D
	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM1);
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_PWM1)) {}

	ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD);
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOD)) {}

    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOA)) {};


	// Configure PD0 and PD1 to PWM for motor control - Configure PA6 for Reverse Motor
	GPIOPinConfigure(GPIO_PD0_M1PWM0);
	GPIOPinConfigure(GPIO_PD1_M1PWM1);
    GPIOPinConfigure(GPIO_PA6_M1PWM2);
	GPIOPinTypePWM(GPIO_PORTD_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    GPIOPinTypePWM(GPIO_PORTA_BASE, GPIO_PIN_6);

	// Gets Clock frequency (40MHz)
	uint32_t freq = SysCtlClockGet();
	// Calculates Period, Using PWM Frequency of 1kHz
	uint32_t Period = freq / 1000;

	// Setting period for Generator 0 for motor control maybe edit period?
	PWMGenPeriodSet(PWM1_BASE, PWM_GEN_0, Period);
	PWMGenConfigure(PWM1_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN);
    PWMGenPeriodSet(PWM1_BASE, PWM_GEN_1, Period);
    PWMGenConfigure(PWM1_BASE, PWM_GEN_1, PWM_GEN_MODE_DOWN);

	// Start with 95% duty cycle to start the robot at max speed & Calculate Pulse Width
	float duty = 0.90;
	uint32_t pulseWidth = (uint32_t) (Period * duty);

	// Set Pulse Width and output at PWM Mod 1 for PWM0 and PWM1 to PD0 and PD1
	PWMPulseWidthSet(PWM1_BASE, PWM_OUT_0, pulseWidth);
	PWMPulseWidthSet(PWM1_BASE, PWM_OUT_1, pulseWidth);
    // Set Pulse Width and output of PWM Mod 1 for PWM2 to be 0
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_2, pulseWidth);

    // Starting false initially to start off off
	PWMOutputState(PWM1_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT | PWM_OUT_2_BIT, false);

	// Enable the PWM module 1 Generator 0: This will enable Motor Control
	PWMGenEnable(PWM1_BASE, PWM_GEN_0);
    PWMGenEnable(PWM1_BASE, PWM_GEN_1);
}

// Timer Initialization
void timer_init(void) {
	// Enable Timer Peripheral and set to periodic (reach 0 and resets)
	SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER0);
	TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);

	float frequency = 1/0.050; // frequency = 1 / 50[ms]
	uint32_t load = (SysCtlClockGet() / frequency) - 1;
	TimerLoadSet(TIMER0_BASE, TIMER_A, load);

	ROM_IntEnable(INT_TIMER0A);
	TimerIntEnable(TIMER0_BASE, TIMER_TIMA_TIMEOUT);

}

// Send Message through UART0 & UART1
void UARTMessage(void) {
	char *message = "Please enter 3-letter commands form the Bluetooth terminal:";
	uint32_t numChars = strlen(message);
	while(numChars--){
		ROM_UARTCharPut(UART0_BASE, *message);
		ROM_UARTCharPut(UART1_BASE, *message);
		*message++;
	}
}

// UART0 Interrupt Handler
void UART0IntHandler(void) {

	uint32_t UART0Status;
	// Get the interrupt status.
	UART0Status = ROM_UARTIntStatus(UART0_BASE, true);

	// Clear the asserted interrupts.
	ROM_UARTIntClear(UART0_BASE, UART0Status);

	// Loop while there are characters in the receive FIFO.
	while(ROM_UARTCharsAvail(UART0_BASE)) {

		// Read in characters from UART0 And right them back to UART0 only
		ROM_UARTCharPutNonBlocking(UART0_BASE, ROM_UARTCharGetNonBlocking(UART0_BASE));
	}
}

// UART1 Interrupt Handler
void UART1IntHandler(void)
{
    uint32_t UART1Status;
    // Get the interrupt status.
    UART1Status = ROM_UARTIntStatus(UART1_BASE, true);

    // Clear the asserted interrupts.
    ROM_UARTIntClear(UART1_BASE, UART1Status);

    // Loop while there are characters in the receive FIFO.
    while(ROM_UARTCharsAvail(UART1_BASE))
    {
        // Read the next character from the UART
    	char c = ROM_UARTCharGetNonBlocking(UART1_BASE);

    	// Write it back to UART1 and write it to UART0
    	ROM_UARTCharPutNonBlocking(UART1_BASE, c);
    	ROM_UARTCharPutNonBlocking(UART0_BASE, c);

    	command[count] = c;

        // Delay for 1 millisecond.  Each SysCtlDelay is about 3 clocks.
        SysCtlDelay(SysCtlClockGet() / (1000 * 3));
        count++;
        if (count == 3) {
            flag = 1;
            count = 0;
            return;
        }
    }

}

//Timer0 interrupt handler
void Timer0IntHandler(void){
	uint32_t Tstatus;
	Tstatus = ROM_TimerIntStatus(TIMER0_BASE, true);
	TimerIntClear(TIMER0_BASE, Tstatus);  // clear the interrupt sensor
	ADCProcessorTrigger(ADC1_BASE, 2);    // trigger front distance sensor
}

// ADC0 Interrupt Handler
void ADC0IntHandler(void) {
	// Clear the interrupt on ADC0
	ADCIntClear(ADC0_BASE, 1);
	// Temporary Variable to get data
	uint32_t ui32ADC0Val[4];

	ADCSequenceDataGet(ADC0_BASE, 1, ui32ADC0Val);

	float adcVal = 0;
	int i;
	for(i = 0; i < 4; i++) {
		adcVal += ui32ADC0Val[i];
	}
	adcVal = adcVal/4;

	// Convert to cm
	rightDistance = -1.858203*pow(10,-9)*pow(adcVal,3) + 1.3214630459*pow(10, -5)*pow(adcVal, 2) - 0.03356491643966*adcVal + 35.53685369418802;
    if(rightDistance > 15.00) {
      RightTurn();
    }
    else {
      PID();
    }

}

void PID(void){ //Lab 7: Step 2

   GPIOPinWrite(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED, GREEN_LED); //turn on Green LED to indicate

	float currError, dutyCycle, P, D, I, adjustment;
	float Kp, Kd, Ki;
	//  Set constant K values
    if(sumError > 0.5){
      sumError = 0.5;
    }
    else if(sumError < -0.5){
      sumError = -0.5;
    }
	Kp = 0.2;
    Kd = 0.05;// 0.2
	Ki = 0.05;//.005
	// Gets Clock frequency (40MHz)
	uint32_t freq = SysCtlClockGet();
	// Calculates Period, Using PWM Frequency of 1kHz
	uint32_t period = freq / 1000;
	// To speed up and speed down
	dutyCycle = 0.6;
	currError = targetDistance - rightDistance;
	P = Kp * currError;
	D = Kd * (currError - prevError);
	I = Ki * sumError;


    adjustment = P+D+I;
    leftDuty = dutyCycle + adjustment;
    rightDuty = dutyCycle - adjustment;
    if(leftDuty < 0.35){
        leftDuty = 0.35;
    }
    if(leftDuty > 0.85){
        leftDuty = 0.85;
    }
    if(rightDuty < 0.35){
        rightDuty = 0.35;
    }
    if(rightDuty > 0.85){
        rightDuty = 0.85;
    }
	sumError = sumError + currError;
	prevError = currError;
	pulseWidthRight = (uint32_t) (period * rightDuty);
	pulseWidthLeft = (uint32_t) (period * leftDuty);
	PWMPulseWidthSet(PWM1_BASE, PWM_OUT_1, pulseWidthRight);
	PWMPulseWidthSet(PWM1_BASE, PWM_OUT_0, pulseWidthLeft);

}

// Compares 3 letter commands entered in terminal with commands in table
void compareFunctions(void){
	int i;
	for(i = 0; i < numFunctions; i++){
		if(strncmp(table[i].cmd, command, 3) == 0){
			table[i].function();
			return;
		}
	}
	char *err = " Error: Command Not Found ";
	uint32_t numchars = strlen(err);
		while(numchars--){
			ROM_UARTCharPut(UART0_BASE, *err);
			ROM_UARTCharPut(UART1_BASE, *err);
			*err++;
		}
}

void start(void) {

	PWMOutputState(PWM1_BASE, PWM_OUT_0_BIT, true);
	PWMOutputState(PWM1_BASE, PWM_OUT_1_BIT, true);
	TimerEnable(TIMER0_BASE, TIMER_A);

}

// Right Turn function, Lab 7: Step 3
void RightTurn(void) {
    GPIOPinWrite(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED, BLUE_LED); //Turn on Blue LED
    // Gets Clock frequency (40MHz)
	uint32_t freq = SysCtlClockGet();
	// Calculates Period, Using PWM Frequency of 1kHz
	uint32_t period = freq / 1000;

    leftDuty = 0.25; //faster left, might need to adjust DESCRIPTIONS ARE FLIPPED
    rightDuty = 0.8; //slower right, might need to adjust

    pulseWidthRight = (uint32_t) (period * rightDuty);
	pulseWidthLeft = (uint32_t) (period * leftDuty);
	PWMPulseWidthSet(PWM1_BASE, PWM_OUT_0, pulseWidthLeft);
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_1, pulseWidthRight);
    uint32_t delay = SysCtlClockGet() / 3; // 1 second delay
      SysCtlDelay(delay);

}

// U Turn Function, Lab 7: Step 4
void UTurn(void){
    GPIOPinWrite(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED, RED_LED);
    // Gets Clock frequency (40MHz)
    uint32_t freq = SysCtlClockGet();
    // Calculates Period, Using PWM Frequency of 1kHz
    uint32_t period = freq / 1000;


    float Backward_leftDuty = 0.5;
    float Forward_rightDuty = 0.5;
    // create the local variable instead of calling the global
    uint32_t pw_left_back = (uint32_t) (period * Backward_leftDuty);
    uint32_t pw_right_fwd = (uint32_t) (period * Forward_rightDuty);

    PWMOutputState(PWM1_BASE, PWM_OUT_1_BIT | PWM_OUT_0_BIT | PWM_OUT_2_BIT, false);

    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_2, pw_left_back);
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_0, pw_right_fwd); //Left forward pwm set to 0

    PWMOutputState(PWM1_BASE, PWM_OUT_0_BIT | PWM_OUT_2_BIT, true);

//     uint32_t delayCycles = (SysCtlClockGet() / 1000 / 3) * 750;
//     SysCtlDelay(delayCycles);

}

void ADC1IntHandler(void) {
	ADCIntClear(ADC1_BASE, 2);
	// Temporary Variable to get data
	uint32_t ui32ADC1Val[4];
	ADCSequenceDataGet(ADC1_BASE, 2, ui32ADC1Val);

	float adcVal = 0;
	int i;
	for(i = 0; i < 4; i++) {
		adcVal += ui32ADC1Val[i];
	}
	adcVal = adcVal/4;
	// Convert to cm
	frontDistance = -1.858203*pow(10,-9)*pow(adcVal,3) + 1.3214630459*pow(10, -5)*pow(adcVal, 2) - 0.03356491643966*adcVal + 35.53685369418802;
//    UTurn();

    if(frontDistance < 8) {
//      GPIOPinWrite(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED, RED_LED);
      UTurn_status = true;
      UTurn();
    }
    else if(UTurn_status && frontDistance < 14.00){
//      GPIOPinWrite(GPIO_PORTF_BASE, RED_LED|BLUE_LED|GREEN_LED, GREEN_LED);
      UTurn();
    }
    else if(UTurn_status && frontDistance >= 14.00){
      UTurn_status = false;

       //Have robot go straight again
       // Gets Clock frequency (40MHz)
	   uint32_t freq = SysCtlClockGet();
	   // Calculates Period, Using PWM Frequency of 1kHz
       uint32_t period = freq / 1000;
       float duty = 0.6;
       pulseWidthRight = (uint32_t) (period * duty);
	   pulseWidthLeft = (uint32_t) (period * duty);

       PWMOutputState(PWM1_BASE, PWM_OUT_2_BIT | PWM_OUT_1_BIT | PWM_OUT_0_BIT, false); // turn off one and 2

	   PWMPulseWidthSet(PWM1_BASE, PWM_OUT_0, pulseWidthLeft);
	   PWMPulseWidthSet(PWM1_BASE, PWM_OUT_1, pulseWidthRight);

       PWMOutputState(PWM1_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, true); // turn on 0 and 1
    }


    if(!UTurn_status){
    	ADCProcessorTrigger(ADC0_BASE, 1); // trigger right distance sensor
    }

}

