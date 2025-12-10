/*
 * ******************************************************************
 * ZYNTHIAN PROJECT: Zyncontrol Library for Zynthian Kit V5
 * 
 * Initialize & configure control hardware for Zynthian Kit V5
 * 
 * Copyright (C) 2015-2023 Fernando Moyano <jofemodo@zynthian.org>
 *
 * ******************************************************************
 * 
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 of
 * the License, or any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * For a full copy of the GNU General Public License see the LICENSE.txt file.
 * 
 * ******************************************************************
 */

#include <stdio.h>
#include <stdlib.h>

#include "gpiod_callback.h"
#include "zynpot.h"
#include "zyncoder.h"
#include "tpa6130.h"

//-----------------------------------------------------------------------------
// Zynface V5
//-----------------------------------------------------------------------------

#ifdef ZYNAPTIK_CONFIG
#include "zynaptik.h"
#else
#define RBPI_GPIO_EXT1  24 // wiringPi 4
#define RBPI_GPIO_EXT2  23 // wiringPi 5
#endif

//-----------------------------------------------------------------------------
// GPIO Expander 1
//-----------------------------------------------------------------------------

#define MCP23017_1_BASE_PIN 100
#define MCP23017_1_I2C_ADDRESS 0x27
#define MCP23017_1_INTA_PIN  0 // wiringPi 21
#define MCP23017_1_INTB_PIN  3 // wiringPi 22

void zynmcp23017_ISR_bankA_1() {
	zynmcp23017_ISR(0, 0);
}
void zynmcp23017_ISR_bankB_1() {
	zynmcp23017_ISR(0, 1);
}
void (*zynmcp23017_ISRs_1[2]) = {
	zynmcp23017_ISR_bankA_1,
	zynmcp23017_ISR_bankB_1
};

//-----------------------------------------------------------------------------
// GPIO Expander 2
//-----------------------------------------------------------------------------

#define MCP23017_2_BASE_PIN 200
#define MCP23017_2_I2C_ADDRESS 0x26
#define MCP23017_2_INTA_PIN 21 // wiringPi 0
#define MCP23017_2_INTB_PIN 22 // wiringPi 2

void zynmcp23017_ISR_bankA_2() {
	zynmcp23017_ISR(1, 0);
}
void zynmcp23017_ISR_bankB_2() {
	zynmcp23017_ISR(1, 1);
}
void (*zynmcp23017_ISRs_2[2]) = {
	zynmcp23017_ISR_bankA_2,
	zynmcp23017_ISR_bankB_2
};

//-----------------------------------------------------------------------------
// 2 x zynmcp23017
//-----------------------------------------------------------------------------

void init_zynmcp23017s() {
	reset_zynmcp23017s();
	setup_zynmcp23017(0, MCP23017_1_BASE_PIN, MCP23017_1_I2C_ADDRESS, MCP23017_1_INTA_PIN, MCP23017_1_INTB_PIN, zynmcp23017_ISRs_1);
	setup_zynmcp23017(1, MCP23017_2_BASE_PIN, MCP23017_2_I2C_ADDRESS, MCP23017_2_INTA_PIN, MCP23017_2_INTB_PIN, zynmcp23017_ISRs_2);
}

//-----------------------------------------------------------------------------
// 30 x ZynSwitches (16 on MCP23017_1, 8 on MCP23017_2)
//-----------------------------------------------------------------------------

extern uint16_t num_zynswitches;

void init_zynswitches() {
        reset_zynswitches();
        int i;
        fprintf(stderr, "ZynCoreMANIAV5: Setting-up 20+4 x Zynswitches...\n");
        setup_zynswitch(3, 215, 1);
        setup_zynswitch(2, 200, 1);
        setup_zynswitch(1, 107, 1);
        setup_zynswitch(0, 108, 1);

        // ROW 1
        setup_zynswitch(23, 112, 1);
        setup_zynswitch(22, 103, 1);
        setup_zynswitch(21, 204, 1);
        setup_zynswitch(20, 211, 1);

        setup_zynswitch(19, 113, 1);
        setup_zynswitch(18, 102, 1);
        setup_zynswitch(17, 205, 1);
        setup_zynswitch(16, 210, 1);

        setup_zynswitch(15, 114, 1);
        setup_zynswitch(14, 101, 1);
        setup_zynswitch(13, 206, 1);
        setup_zynswitch(12, 209, 1);

        setup_zynswitch(11, 115, 1);
        setup_zynswitch(10, 100, 1);
        setup_zynswitch(9, 207, 1);
        setup_zynswitch(8, 208, 1);

        setup_zynswitch(7, 111, 1);
        setup_zynswitch(6, 104, 1);
        setup_zynswitch(5, 203, 1);
        setup_zynswitch(4, 212, 1);

}

//-----------------------------------------------------------------------------
// 4 x Zynpòts (Analog Encoder RV112)
//-----------------------------------------------------------------------------

void init_zynpots() {
        reset_zyncoders();
        reset_zynpots();

        fprintf(stderr, "ZynCoreMANIAV5: Setting-up Zynpots => 4 x PEC11 ...\n");
        setup_zyncoder(3, MCP23017_2_BASE_PIN + 13, MCP23017_2_BASE_PIN + 14);
        setup_zyncoder(2, MCP23017_2_BASE_PIN + 2, MCP23017_2_BASE_PIN + 1);
        setup_zyncoder(1, MCP23017_1_BASE_PIN + 5, MCP23017_1_BASE_PIN + 6);
        setup_zyncoder(0, MCP23017_1_BASE_PIN + 10, MCP23017_1_BASE_PIN + 9);
        int i;
        for (i=0;i<4;i++) {
                setup_zynpot(i,ZYNPOT_ZYNCODER,i);
        }
}

void end_zynpots() {
	reset_zynpots();
}

//-----------------------------------------------------------------------------
// Zyncontrol Initialization
//-----------------------------------------------------------------------------

#ifdef TPA6130_DRIVER
uint8_t set_hpvol(uint8_t vol) { return tpa6130_set_volume(vol); }
uint8_t get_hpvol() { return tpa6130_get_volume(); }
uint8_t get_hpvol_max() { return tpa6130_get_volume_max(); }
#endif

int init_zyncontrol() {
	gpiod_init_callbacks();
	#ifdef TPA6130_DRIVER
	tpa6130_init();
	#endif
	init_zynmcp23017s();
	init_zynswitches();
	init_zynpots();
	#ifdef ZYNAPTIK_CONFIG
	init_zynaptik();
	#endif
	gpiod_start_callbacks();
	return 1;
}

int end_zyncontrol() {
	gpiod_stop_callbacks();
	#ifdef ZYNAPTIK_CONFIG
	end_zynaptik();
	#endif
	end_zynpots();
	reset_zyncoders();
	reset_zynswitches();
	reset_zynmcp23017s();
	#ifdef TPA6130_DRIVER
	tpa6130_end();
	#endif
	return 1;
}

//-----------------------------------------------------------------------------
