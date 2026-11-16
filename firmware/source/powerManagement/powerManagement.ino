#include "ch32v003fun.h"
#include <stdbool.h>
#include <string.h>

// --- Pin Definitions ---
#define PIN_LED         1 // PA1 (Output, High = ON)

#define PIN_MOSFET      1 // PC1 (Output, Low = ON)
#define PIN_STATUS      2 // PC2 (Input, Charge Status)
#define PIN_PG          3 // PC3 (Input, Low = Power applied)

#define PIN_BTN_PWR     0 // PD0 (Input, Low = Pressed)
#define PIN_BTN_UP      2 // PD2 (Input, Low = Pressed)
#define PIN_BTN_OK      3 // PD3 (Input, Low = Pressed)
#define PIN_BTN_RIGHT   4 // PD4 (Input, Low = Pressed)

// UART Pins (Default for USART1)
#define PIN_UART_TX     5 // PD5
#define PIN_UART_RX     6 // PD6

// --- Battery Thresholds (mV) ---
#define BATT_95 4100
#define BATT_80 3830
#define BATT_60 3700
#define BATT_40 3610
#define BATT_20 3500
#define BATT_5  3200 
#define BATT_SHUTDOWN 3000 

typedef enum {
    STATE_STANDBY,
    STATE_OFF_WAKE,
    STATE_ON
} SystemState;

SystemState current_state = STATE_STANDBY;
uint32_t last_batt_blink = 0;
uint32_t low_batt_start = 0; 
bool trigger_shutdown_flag = false;

// --- Apple Breathing LED Curve ---
const uint8_t apple_breath[] = {
    0, 0, 1, 2, 4, 6, 8, 10, 13, 16, 18, 21, 23, 24, 25, 25, 
    25, 25, 24, 23, 21, 18, 16, 13, 10, 8, 6, 4, 2, 1, 0, 0
};

// --- Hardware Control Functions ---
// Swapped to Active High: BSHR sets bit to 1 (High), BCR clears bit to 0 (Low)
void led_on()  { GPIOA->BSHR = (1 << PIN_LED); }  
void led_off() { GPIOA->BCR = (1 << PIN_LED); } 

void mosfet_on()  { GPIOC->BCR = (1 << PIN_MOSFET); }  
void mosfet_off() { GPIOC->BSHR = (1 << PIN_MOSFET); } 

bool btn_pwr_pressed()   { return !(GPIOD->INDR & (1 << PIN_BTN_PWR)); }
bool btn_up_pressed()    { return !(GPIOD->INDR & (1 << PIN_BTN_UP)); }
bool btn_ok_pressed()    { return !(GPIOD->INDR & (1 << PIN_BTN_OK)); }
bool btn_right_pressed() { return !(GPIOD->INDR & (1 << PIN_BTN_RIGHT)); }

bool pg_active()   { return !(GPIOC->INDR & (1 << PIN_PG)); }
bool status_high() { return (GPIOC->INDR & (1 << PIN_STATUS)); }

// Returns 0=Unplugged, 1=Charging, 2=Full
uint8_t get_charge_status() {
    if (!pg_active()) return 0;
    if (!status_high()) return 1;
    return 2;
}

// --- UART Functions ---
void uart_send_char(char c) {
    while(!(USART1->STATR & USART_STATR_TXE));
    USART1->DATAR = c;
}

void uart_send_str(const char* str) {
    while(*str) uart_send_char(*str++);
}

void check_and_report_state(bool force) {
    static uint16_t last_state = 0xFFFF;
    
    uint16_t current_state_bits = 
        (btn_pwr_pressed() ? 1 : 0) |
        ((btn_up_pressed() ? 1 : 0) << 1) |
        ((btn_ok_pressed() ? 1 : 0) << 2) |
        ((btn_right_pressed() ? 1 : 0) << 3) |
        (get_charge_status() << 4);

    if (force || current_state_bits != last_state) {
        last_state = current_state_bits;
        
        uart_send_str("ST:P");
        uart_send_char((current_state_bits & 1) ? '1' : '0');
        uart_send_str(",U");
        uart_send_char((current_state_bits & 2) ? '1' : '0');
        uart_send_str(",O");
        uart_send_char((current_state_bits & 4) ? '1' : '0');
        uart_send_str(",R");
        uart_send_char((current_state_bits & 8) ? '1' : '0');
        uart_send_str(",C");
        uart_send_char('0' + get_charge_status());
        uart_send_str("\r\n");
    }
}

void handle_uart_rx() {
    static char rx_buf[16];
    static uint8_t rx_idx = 0;

    while (USART1->STATR & USART_STATR_RXNE) {
        char c = USART1->DATAR;
        if (c == '\n' || c == '\r') {
            if (rx_idx > 0) {
                rx_buf[rx_idx] = 0; 
                if (strcmp(rx_buf, "CMD:SHUTDOWN") == 0) {
                    trigger_shutdown_flag = true;
                } else if (strcmp(rx_buf, "CMD:STATUS") == 0) {
                    check_and_report_state(true);
                }
                rx_idx = 0;
            }
        } else if (rx_idx < sizeof(rx_buf) - 1) {
            rx_buf[rx_idx++] = c;
        }
    }
}

// Background poller to inject into blocking animation loops
void poll_system_events() {
    handle_uart_rx();
    check_and_report_state(false);
}

// --- Hardware Initialization ---
void init_hardware() {
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC | 
                      RCC_APB2Periph_GPIOD | RCC_APB2Periph_ADC1 | 
                      RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1;

    RCC->CFGR0 &= ~(0x1F<<11); 
    RCC->CFGR0 |= (8<<11); 

    // GPIOA: PA1 (LED Out)
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xF << (4*1))) | (0x3 << (4*1)); 

    // GPIOC: PC1 (MOSFET Out), PC2, PC3 (Inputs + PU)
    GPIOC->CFGLR = (GPIOC->CFGLR & ~( (0xF << (4*1)) | (0xF << (4*2)) | (0xF << (4*3)) ))
                 | (0x3 << (4*1)) // PC1 PP Out
                 | (0x8 << (4*2)) // PC2 Input PU/PD
                 | (0x8 << (4*3)); // PC3 Input PU/PD
    GPIOC->OUTDR |= (1 << PIN_PG) | (1 << PIN_STATUS); // Enable Pull-Ups
    
    mosfet_off();
    led_off(); // Now pulls the pin LOW

    // GPIOD: PD0, PD2, PD3, PD4 (Inputs + PU), PD5 (UART TX), PD6 (UART RX)
    GPIOD->CFGLR = (GPIOD->CFGLR & ~( (0xF << (4*0)) | (0xF << (4*2)) | (0xF << (4*3)) | 
                                      (0xF << (4*4)) | (0xF << (4*5)) | (0xF << (4*6)) ))
                 | (0x8 << (4*0)) // PD0 Input PU/PD
                 | (0x8 << (4*2)) // PD2 Input PU/PD
                 | (0x8 << (4*3)) // PD3 Input PU/PD
                 | (0x8 << (4*4)) // PD4 Input PU/PD
                 | (0xB << (4*5)) // PD5 AF_PP (UART TX)
                 | (0x8 << (4*6)); // PD6 Input PU/PD (UART RX)
    GPIOD->OUTDR |= (1 << PIN_BTN_PWR) | (1 << PIN_BTN_UP) | (1 << PIN_BTN_OK) | 
                    (1 << PIN_BTN_RIGHT) | (1 << PIN_UART_RX);

    // UART INIT: 115200 baud (Assuming 48MHz System Clock)
    USART1->BRR = 48000000 / 115200; 
    USART1->CTLR1 = USART_CTLR1_TE | USART_CTLR1_RE | USART_CTLR1_UE;

    // ---- EXTI WAKEUP (DEEP SLEEP WAKE) ----
    // PC2, PC3 mapping (Port C = 2), PD0 mapping (Port D = 3)
    AFIO->EXTICR = (2 << (2*2)) | (2 << (3*2)) | (3 << (0*2)); 
    EXTI->EVENR |= (1 << PIN_PG) | (1 << PIN_STATUS) | (1 << PIN_BTN_PWR); 
    EXTI->FTENR |= (1 << PIN_PG) | (1 << PIN_STATUS) | (1 << PIN_BTN_PWR); 
    EXTI->RTENR |= (1 << PIN_PG) | (1 << PIN_STATUS);                  
}

// --- ADC & Battery Functions ---
void init_adc() {
    RCC->APB2PRSTR |= RCC_APB2Periph_ADC1;
    RCC->APB2PRSTR &= ~RCC_APB2Periph_ADC1;
    ADC1->RSQR3 = 8;         
    ADC1->SAMPTR2 = (7 << (3*8)); 
    ADC1->CTLR2 |= ADC_ADON | (1 << 20) | (7 << 17);
    Delay_Ms(1);
    ADC1->CTLR2 |= ADC_RSTCAL;
    while(ADC1->CTLR2 & ADC_RSTCAL);
    ADC1->CTLR2 |= ADC_CAL;
    while(ADC1->CTLR2 & ADC_CAL);
}

uint32_t get_battery_mv() {
    ADC1->STATR &= ~(ADC_EOC | ADC_STRT); 
    ADC1->CTLR2 |= ADC_SWSTART; 
    uint32_t timeout = 100000;
    while(!(ADC1->STATR & ADC_EOC) && timeout > 0) timeout--;
    if(timeout == 0) return 9999; 
    uint32_t adc_val = ADC1->RDATAR;
    if(adc_val == 0) return 0;
    return (1200 * 1023) / adc_val;
}

// ==========================================
// ABORTABLE BATTERY ANIMATION LOGIC
// ==========================================

int delay_abortable(uint32_t ms, uint32_t release_time) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        poll_system_events();
        if (trigger_shutdown_flag) return 2;
        if (btn_pwr_pressed()) {
            if (millis() - release_time <= 750) return 1;
            else return 2;
        }
    }
    return 0;
}

int blink_led_abortable(int count, uint32_t ms_on, uint32_t ms_off, uint32_t release_time) {
    for(int i = 0; i < count; i++) {
        led_on();
        int res = delay_abortable(ms_on, release_time);
        if(res) { led_off(); return res; }
        
        led_off();
        if(i < count - 1) {
            res = delay_abortable(ms_off, release_time);
            if(res) return res;
        }
    }
    return 0;
}

int show_battery_level_abortable(uint32_t batt_mv, uint32_t release_time) {
    int res = 0;
    if(batt_mv < BATT_5) res = blink_led_abortable(3, 100, 100, release_time);
    else if(batt_mv < BATT_20) res = blink_led_abortable(1, 300, 300, release_time);
    else if(batt_mv < BATT_40) res = blink_led_abortable(2, 300, 300, release_time);
    else if(batt_mv < BATT_60) res = blink_led_abortable(3, 300, 300, release_time);
    else if(batt_mv < BATT_80) res = blink_led_abortable(4, 300, 300, release_time);
    else { 
        res = blink_led_abortable(4, 300, 300, release_time);
        if(res) return res;
        res = delay_abortable(300, release_time);
        if(res) return res;
        res = blink_led_abortable(3, 100, 100, release_time);
    }
    return res;
}

void blink_led(int count, uint32_t ms_on, uint32_t ms_off) {
    for(int i = 0; i < count; i++) {
        led_on(); Delay_Ms(ms_on);
        led_off(); if(i < count - 1) Delay_Ms(ms_off);
    }
}

void show_battery_level(uint32_t batt_mv) {
    show_battery_level_abortable(batt_mv, 0); 
}

// ==========================================
// HARDWARE SEQUENCES
// ==========================================

void mosfet_dac_soft_start() {
    for (int duty = 1; duty <= 16; duty++) {
        for (int cycle = 0; cycle < 5000; cycle++) {
            GPIOC->BCR = (1 << PIN_MOSFET);
            for(volatile int i = 0; i < duty; i++) { __asm("nop"); }
            GPIOC->BSHR = (1 << PIN_MOSFET);
            for(volatile int i = 0; i < (16 - duty); i++) { __asm("nop"); }
        }
    }
    GPIOC->BCR = (1 << PIN_MOSFET);
}

void shutdown_sequence() {
    trigger_shutdown_flag = false;
    
    // Serial Notification of Shutdown
    uart_send_str("EVT:SHUTDOWN\r\n");

    // 2-second pre-cutout wait time
    for(int i = 0; i < 20; i++) {
        poll_system_events();
        Delay_Ms(100);
    }
    
    mosfet_off();
    current_state = STATE_STANDBY;
}

// ==========================================
// MAIN LOOP
// ==========================================

void setup() {
    init_hardware();
    init_adc();
}

void loop() {
    uint32_t now = millis(); 
    uint32_t batt_mv = get_battery_mv();

    poll_system_events(); // Pump UART buffers & check serial state overrides

    if(trigger_shutdown_flag && current_state == STATE_ON) {
        blink_led(2, 300, 300);
        shutdown_sequence();
        return;
    }

    switch(current_state) {
        
        case STATE_STANDBY: { 
            if (pg_active() && !status_high()) {
                // --- CHARGING: 20kHz Software PWM Breathing ---
                for (int i = 0; i < 32; i++) {
                    uint8_t on_time = apple_breath[i];
                    uint8_t off_time = 50 - on_time; 
                    
                    for (int j = 0; j < 1000; j++) {
                        if (on_time > 0) { led_on(); Delay_Us(on_time); }
                        if (off_time > 0) { led_off(); Delay_Us(off_time); }
                        if (!pg_active() || btn_pwr_pressed() || status_high()) break;
                    }
                    poll_system_events();
                    if (!pg_active() || btn_pwr_pressed() || status_high()) break;
                    
                    if (i == 31) {
                        led_off();
                        for(int j=0; j<80; j++) {
                            Delay_Ms(1);
                            if (!pg_active() || btn_pwr_pressed() || status_high()) break;
                        }
                    }
                }
            } 
            else if (pg_active() && status_high() && batt_mv > 4000) {
                // --- FULLY CHARGED (>4.0V): Solid 50% PWM ---
                for (int j = 0; j < 100; j++) {
                    led_on(); Delay_Us(25);
                    led_off(); Delay_Us(25);
                    if (btn_pwr_pressed() || !pg_active() || !status_high()) break;
                }
            } 
            else {
                // --- UNPLUGGED -OR- NO BATTERY (<4.0V): True Deep Sleep ---
                led_off();
                PWR->CTLR &= ~PWR_CTLR_PDDS; 
                PFIC->SCTLR |= (1<<2);       
                __WFE();                     
                SystemInit48HSI();           
            }
            
            if (btn_pwr_pressed()) {
                current_state = STATE_OFF_WAKE;
            }
            break;
        }

        case STATE_OFF_WAKE: { 
            led_on();
            while(btn_pwr_pressed()) poll_system_events(); 
            led_off();
            
            uint32_t release_time = millis();
            bool second_press = false;

            int abort_reason = show_battery_level_abortable(batt_mv, release_time);

            if (abort_reason == 1) {
                second_press = true; 
            } 
            else if (abort_reason == 0) {
                while(millis() - release_time <= 750) {
                    poll_system_events();
                    if (btn_pwr_pressed()) {
                        second_press = true;
                        break;
                    }
                }
            }

            if(second_press || trigger_shutdown_flag) {
                trigger_shutdown_flag = false; // Reset if triggered during wake
                uint32_t hold_start = millis();

                while(btn_pwr_pressed()) {
                    poll_system_events();
                    if(millis() - hold_start >= 2000) break; 
                    if((millis() / 100) % 2 == 0) led_on(); else led_off();
                }
                led_off(); 

                if(millis() - hold_start >= 2000) {
                    // Lockout boot if battery is <3200mV AND unplugged
                    if(batt_mv >= BATT_5 || pg_active()) {
                        led_on(); Delay_Ms(300); 
                        mosfet_dac_soft_start();
                        while(btn_pwr_pressed()) poll_system_events(); 
                        led_off();
                        current_state = STATE_ON;
                        last_batt_blink = millis();
                        low_batt_start = 0; // Reset sag timer on boot
                    } else {
                        blink_led(3, 100, 100); 
                        current_state = STATE_STANDBY;
                    }
                } else {
                    current_state = STATE_STANDBY; 
                }
            } else {
                current_state = STATE_STANDBY;
            }
            break;
        }

        case STATE_ON: { 
            // 1. Continuous Low Voltage Sag Check
            if(batt_mv < BATT_SHUTDOWN && !pg_active()) {
                if(low_batt_start == 0) {
                    low_batt_start = now; 
                } else if(now - low_batt_start >= 1000) {
                    blink_led(2, 300, 300);
                    shutdown_sequence();
                    break; 
                }
            } else {
                low_batt_start = 0; 
            }

            // 2. Background battery indicator
            if(now - last_batt_blink >= 3500 && !btn_pwr_pressed()) {
                show_battery_level(batt_mv);
                last_batt_blink = millis();
            }

            // 3. Button Actions (Power button long press for shutdown)
            if(btn_pwr_pressed()) {
                uint32_t press_start = millis();
                bool shutdown_triggered = false;

                while(btn_pwr_pressed()) {
                    poll_system_events();
                    uint32_t held_time = millis() - press_start;

                    if(held_time >= 4000) {
                        shutdown_triggered = true;
                        break; 
                    }
                    else if(held_time >= 2000) {
                        if((millis() / 100) % 2 == 0) led_on(); else led_off();
                    }
                    else {
                        led_off(); 
                    }
                }

                led_off(); 

                if (shutdown_triggered) {
                    blink_led(2, 300, 300);
                    shutdown_sequence();
                }
                last_batt_blink = millis(); 
            }
            break;
        }
    }
}