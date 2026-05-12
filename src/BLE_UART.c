/**
 * @file BLE_UART.c
 *
 * @brief Source code for the BLE_UART driver.
 *
 * This file contains the function definitions for the BLE_UART driver.
 *
 * It interfaces with the Adafruit Bluefruit LE UART Friend Bluetooth Low Energy (BLE) module, which uses the UART communication protocol.
 *  - Product Link: https://www.adafruit.com/product/2479
 *
 * The following connections must be made:
 *  - BLE UART MOD  (Pin 1)     <-->  MSP432 LaunchPad Pin P1.6
 *  - BLE UART CTS  (Pin 2)     <-->  MSP432 LaunchPad GND
 *  - BLE UART TXO  (Pin 3)     <-->  MSP432 LaunchPad Pin P9.6 (PM_UCA3RXD)
 *  - BLE UART RXI  (Pin 4)     <-->  MSP432 LaunchPad Pin P9.7 (PM_UCA3TXD)
 *  - BLE UART VIN  (Pin 5)     <-->  MSP432 LaunchPad VCC (3.3V)
 *  - BLE UART RTS  (Pin 6)     <-->  Not Connected
 *  - BLE UART GND  (Pin 7)     <-->  MSP432 LaunchPad GND
 *  - BLE UART DFU  (Pin 8)     <-->  Not Connected
 *
 * @note For more information regarding the Enhanced Universal Serial Communication Interface (eUSCI),
 * refer to the MSP432Pxx Microcontrollers Technical Reference Manual
 *
 * @author Robert Moore
 *
 */

#include "../inc/BLE_UART.h"

#include <stdio.h>

#define BLE_UART_BAUD_DIVIDER 1250U  /* 12 MHz SMCLK / 9600 baud */

static const char *RobotStateName(RobotState state)
{
    switch (state)
    {
        case ROBOT_IDLE: return "IDLE";
        case ROBOT_SONAR_EXPLORING: return "SONAR_EXPLORING";
        case ROBOT_BUMPER_EXPLORING: return "BUMPER_EXPLORING";
        case ROBOT_RETURNING_HOME: return "RETURNING_HOME";
        case ROBOT_DONE: return "DONE";
        case ROBOT_ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

void BLE_UART_Init()
{
    // Configure pins P9.6 and P9.7 to use the primary module function
    // by setting bits 6 and 7 in the SEL0 register and clearing them in SEL1
    P9->SEL0 |= 0xC0;
    P9->SEL1 &= ~0xC0;

    // Configure the P1.6 pin as an output GPIO pin by clearing bit 6 of SEL0 and SEL1
    // and setting bit 6 of the DIR register for P1. 
    P1->SEL0 &= ~0x40; 
    P1->SEL1 &= ~0x40;
    P1->DIR |= 0x40;

    // Hold the EUSCI_A3 module in the reset state by setting the UCSWRST bit in the CTLW0 register
    EUSCI_A3->CTLW0 |= 0x01;

    // Clear all of the bits in the Modulation Control Word register
    EUSCI_A3->MCTLW &= ~0xFF;

    // Disable the parity bit by clearing the UCPEN bit in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x8000;

    // Select odd parity for the parity bit by clearing the UCPAR bit in the CTLW0 register.
    EUSCI_A3->CTLW0 &= ~0x4000;

    // Set the bit order to LSB by clearing the UCMSB bit in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x2000;

    // Select 8-bit character length by clearing the UC7BIT in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x1000;

    // Select one stop bit by clearing the UCSPB bit in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x0800;

    // Enable UART mode by writing 00b to the UCMODEx field in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x0600;

    // Disable synchronous mode by clearing the UCSYNC bit in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x0100;

    // Configure the EUSCI_A3 module to use SMCLK as the clock source by writing a value 
    // of 01b to the UCSSELx field in the CTLW0 register
    EUSCI_A3->CTLW0 |= 0x00C0;

    // Set the baud rate value by writing to the UCBRx field in the BRW register
    EUSCI_A3->BRW = BLE_UART_BAUD_DIVIDER;

    // Disable the Transmit Complete Interrupt and the Start Bit Interrupt by clearing Bits 3 and 2 in the IE register
    EUSCI_A3->IE &= ~0x0C;

    // Enable the Transmit Interrupt and the Receive Interrupt by setting bits 3 and 2 in the IE register
    EUSCI_A3->IE |= 0x03;

    // Release the EUSCI_A3 module from the reset state by clearing the UCSWRST bit in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x01;

}

uint8_t BLE_UART_CharAvailable(void)
{
    return (EUSCI_A3->IFG & 0x01) != 0;
}

uint8_t BLE_UART_InChar()
{
    // Check the Receive Interrupt flag (UCRXIFG, Bit 0)
    // in the IFG register and wait if the flag is not set
    // If the UCRXIFG is set, the Receive Buffer (UCAxRXBUF) has
    // received a complete character
    while((EUSCI_A3->IFG & 0x01) == 0);
    
    // Return the data from the Receive Buffer (UCAxRXBUF)
    // Reading the UCAxRXBUF will reset the UXRXIFG flag
    return EUSCI_A3->RXBUF;
}

uint8_t BLE_UART_InCharNonBlocking(uint8_t *data)
{
    if (!BLE_UART_CharAvailable())
    {
        return 0;
    }

    if (data != 0)
    {
        *data = EUSCI_A3->RXBUF;
    }
    else
    {
        (void)EUSCI_A3->RXBUF;
    }
    return 1;
}

void BLE_UART_OutChar(uint8_t data)
{
    // Check the Transmit Interrupt flag (UCTXIFG, Bit 1)
    // in the IFG register and wait if the flag is not set
    // If the UCTXIFG is set, then the Transmit Buffer (UCAxTXBUF) is empty
    while((EUSCI_A3->IFG & 0x02) == 0);

    // Write the data to the Transmit Buffer (UCAxTXBUF)
    // Writing to the UCAxTXBUF will clear the UCTXIFG flag
    EUSCI_A3->TXBUF = data;
}

int BLE_UART_InString(char *buffer_pointer, uint16_t buffer_size)
{
    int length = 0;
    int string_size = 0;

    char character = BLE_UART_InChar();

    while(character != LF)
    {
        if (character == BS)
        {
            if (length)
            {
                buffer_pointer--;
                length--;
                BLE_UART_OutChar(BS);
            }
        }
        else if (length < buffer_size)
        {
            *buffer_pointer = character;
            buffer_pointer++;
            length++;
            string_size++;
        }
        character = BLE_UART_InChar();
    }
    *buffer_pointer = 0;
    return string_size;
}

void BLE_UART_OutString(const char *pt)
{
    while(*pt)
    {
        BLE_UART_OutChar(*pt);
        pt++;
    }
}

uint8_t Check_BLE_UART_Data(char BLE_UART_Data_Buffer[], const char *data_string)
{
    if (strstr(BLE_UART_Data_Buffer, data_string) != NULL)
    {
        return 0x01;
    }
    else 
    {
        return 0x00;
    }
}

void BLE_UART_Reset()
{
    P1->OUT |= 0x40;
    Clock_Delay1ms(1000);

    BLE_UART_OutString("ATZ\r\n");
    Clock_Delay1ms(3000);

    P1->OUT &= ~0x40;
}

void BLE_UART_LogTelemetry(RobotState state,
                           Pose pose,
                           float sonar_distance_cm)
{
    char buffer[160];
    uint16_t sonar_cm = (uint16_t)sonar_distance_cm;

    snprintf(buffer,
             sizeof(buffer),
             "STATE=%s POS=(%u,%u) HEAD=%s SONAR=%ucm\r\n",
             RobotStateName(state),
             pose.x,
             pose.y,
             Heading_ToString(pose.heading),
             sonar_cm);

    BLE_UART_OutString(buffer);
}
