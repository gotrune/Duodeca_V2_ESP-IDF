#pragma once

#include <cstdint>

/****************************************************************************
| File name: SigmaDSP_parameters.h                                          |
| Generation tool: Powershell                                               |
| Date and time: 11.08.2025 11.05.06                                        |
|                                                                           |
| ADAU1701 parameter and program file header                                |
| SigmaDSP library and its content is developed and maintained by MCUdude.  |
| https://github.com/MCUdude/SigmaDSP                                       |
|                                                                           |
| Huge thanks to the Aida DSP team who have reverse engineered a lot of the |
| Sigma DSP algorithms and made them open source and available to everyone. |
| This library would never have existed if it weren't for the Aida DSP team |
| and their incredible work.                                                |
|                                                                           |
| This file have been generated with the Sigmastudio_project_formatter.sh   |
| script. This file contains all the DSP function block parameters and      |
| addresses. It also contains the program that will be loaded to the        |
| external EEPROM.                                                          |
|                                                                           |
| The *_COUNT macro holds the number of addresses in memory each complete   |
| module takes.                                                             |
|                                                                           |
| The *_ADDR macro holds the current address for the module. Use this macro |
| when changing the behaviour of the modules (EQs, volume etc.).            |
|                                                                           |
| The *_FIXFT macros holds the default value of the module. Use this when   |
| restoring the default parameters.                                         |
|                                                                           |
| The DSP_eeprom_firmware[] array contains the DSP firmware, and can be     |
| loaded using the writeFirmware method in the DSPEEPROM class.             |
| When stored in the external i2c EEPROM, the firmware is automatically     |
| loaded into the DSP on boot if the SELFBOOT pin is tied to Vcc.           |
|                                                                           |
| If you want to load the DSP firmware directly without using an external   |
| EEPROM, you can simply run loadProgram() (located at the bottom of this   |
| file) where you pass the SigmaDSP object as the only parameter.           |
|                                                                           |
****************************************************************************/

/* 7-bit i2c addresses */
#define DSP_I2C_ADDRESS (0x68 >> 1) & 0xFE
#define EEPROM_I2C_ADDRESS (0xA0 >> 1) & 0xFE

// Define readout macro as empty
#define SIGMASTUDIOTYPE_SPECIAL(x) (x)

/* Module Nx2-1 - Stereo Switch Nx2*/
#define MOD_NX2_1_COUNT                                1
#define MOD_NX2_1_STEREOSWSLEW_ADDR                    0
#define MOD_NX2_1_STEREOSWSLEW_FIXPT                   0x00000000
/* Module Mid EQ1 - Medium Size Eq*/
#define MOD_MIDEQ1_COUNT                               60
#define MOD_MIDEQ1_ALG0_STAGE0_B0_ADDR                 1
#define MOD_MIDEQ1_ALG0_STAGE0_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE0_B1_ADDR                 2
#define MOD_MIDEQ1_ALG0_STAGE0_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE0_B2_ADDR                 3
#define MOD_MIDEQ1_ALG0_STAGE0_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE0_A1_ADDR                 4
#define MOD_MIDEQ1_ALG0_STAGE0_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE0_A2_ADDR                 5
#define MOD_MIDEQ1_ALG0_STAGE0_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE1_B0_ADDR                 6
#define MOD_MIDEQ1_ALG0_STAGE1_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE1_B1_ADDR                 7
#define MOD_MIDEQ1_ALG0_STAGE1_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE1_B2_ADDR                 8
#define MOD_MIDEQ1_ALG0_STAGE1_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE1_A1_ADDR                 9
#define MOD_MIDEQ1_ALG0_STAGE1_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE1_A2_ADDR                 10
#define MOD_MIDEQ1_ALG0_STAGE1_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE2_B0_ADDR                 11
#define MOD_MIDEQ1_ALG0_STAGE2_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE2_B1_ADDR                 12
#define MOD_MIDEQ1_ALG0_STAGE2_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE2_B2_ADDR                 13
#define MOD_MIDEQ1_ALG0_STAGE2_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE2_A1_ADDR                 14
#define MOD_MIDEQ1_ALG0_STAGE2_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE2_A2_ADDR                 15
#define MOD_MIDEQ1_ALG0_STAGE2_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE3_B0_ADDR                 16
#define MOD_MIDEQ1_ALG0_STAGE3_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE3_B1_ADDR                 17
#define MOD_MIDEQ1_ALG0_STAGE3_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE3_B2_ADDR                 18
#define MOD_MIDEQ1_ALG0_STAGE3_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE3_A1_ADDR                 19
#define MOD_MIDEQ1_ALG0_STAGE3_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE3_A2_ADDR                 20
#define MOD_MIDEQ1_ALG0_STAGE3_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE4_B0_ADDR                 21
#define MOD_MIDEQ1_ALG0_STAGE4_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE4_B1_ADDR                 22
#define MOD_MIDEQ1_ALG0_STAGE4_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE4_B2_ADDR                 23
#define MOD_MIDEQ1_ALG0_STAGE4_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE4_A1_ADDR                 24
#define MOD_MIDEQ1_ALG0_STAGE4_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE4_A2_ADDR                 25
#define MOD_MIDEQ1_ALG0_STAGE4_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE5_B0_ADDR                 26
#define MOD_MIDEQ1_ALG0_STAGE5_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE5_B1_ADDR                 27
#define MOD_MIDEQ1_ALG0_STAGE5_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE5_B2_ADDR                 28
#define MOD_MIDEQ1_ALG0_STAGE5_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE5_A1_ADDR                 29
#define MOD_MIDEQ1_ALG0_STAGE5_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE5_A2_ADDR                 30
#define MOD_MIDEQ1_ALG0_STAGE5_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE6_B0_ADDR                 31
#define MOD_MIDEQ1_ALG0_STAGE6_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE6_B1_ADDR                 32
#define MOD_MIDEQ1_ALG0_STAGE6_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE6_B2_ADDR                 33
#define MOD_MIDEQ1_ALG0_STAGE6_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE6_A1_ADDR                 34
#define MOD_MIDEQ1_ALG0_STAGE6_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE6_A2_ADDR                 35
#define MOD_MIDEQ1_ALG0_STAGE6_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE7_B0_ADDR                 36
#define MOD_MIDEQ1_ALG0_STAGE7_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE7_B1_ADDR                 37
#define MOD_MIDEQ1_ALG0_STAGE7_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE7_B2_ADDR                 38
#define MOD_MIDEQ1_ALG0_STAGE7_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE7_A1_ADDR                 39
#define MOD_MIDEQ1_ALG0_STAGE7_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE7_A2_ADDR                 40
#define MOD_MIDEQ1_ALG0_STAGE7_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE8_B0_ADDR                 41
#define MOD_MIDEQ1_ALG0_STAGE8_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE8_B1_ADDR                 42
#define MOD_MIDEQ1_ALG0_STAGE8_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE8_B2_ADDR                 43
#define MOD_MIDEQ1_ALG0_STAGE8_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE8_A1_ADDR                 44
#define MOD_MIDEQ1_ALG0_STAGE8_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE8_A2_ADDR                 45
#define MOD_MIDEQ1_ALG0_STAGE8_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE9_B0_ADDR                 46
#define MOD_MIDEQ1_ALG0_STAGE9_B0_FIXPT                0x00800000
#define MOD_MIDEQ1_ALG0_STAGE9_B1_ADDR                 47
#define MOD_MIDEQ1_ALG0_STAGE9_B1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE9_B2_ADDR                 48
#define MOD_MIDEQ1_ALG0_STAGE9_B2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE9_A1_ADDR                 49
#define MOD_MIDEQ1_ALG0_STAGE9_A1_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE9_A2_ADDR                 50
#define MOD_MIDEQ1_ALG0_STAGE9_A2_FIXPT                0x00000000
#define MOD_MIDEQ1_ALG0_STAGE10_B0_ADDR                51
#define MOD_MIDEQ1_ALG0_STAGE10_B0_FIXPT               0x00800000
#define MOD_MIDEQ1_ALG0_STAGE10_B1_ADDR                52
#define MOD_MIDEQ1_ALG0_STAGE10_B1_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE10_B2_ADDR                53
#define MOD_MIDEQ1_ALG0_STAGE10_B2_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE10_A1_ADDR                54
#define MOD_MIDEQ1_ALG0_STAGE10_A1_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE10_A2_ADDR                55
#define MOD_MIDEQ1_ALG0_STAGE10_A2_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE11_B0_ADDR                56
#define MOD_MIDEQ1_ALG0_STAGE11_B0_FIXPT               0x00800000
#define MOD_MIDEQ1_ALG0_STAGE11_B1_ADDR                57
#define MOD_MIDEQ1_ALG0_STAGE11_B1_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE11_B2_ADDR                58
#define MOD_MIDEQ1_ALG0_STAGE11_B2_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE11_A1_ADDR                59
#define MOD_MIDEQ1_ALG0_STAGE11_A1_FIXPT               0x00000000
#define MOD_MIDEQ1_ALG0_STAGE11_A2_ADDR                60
#define MOD_MIDEQ1_ALG0_STAGE11_A2_FIXPT               0x00000000
/* Module PASSE_HAUT - General (2nd order)*/
#define MOD_PASSE_HAUT_COUNT                           5
#define MOD_PASSE_HAUT_ALG0_STAGE0_B0_ADDR             61
#define MOD_PASSE_HAUT_ALG0_STAGE0_B0_FIXPT            0x0079D06E
#define MOD_PASSE_HAUT_ALG0_STAGE0_B1_ADDR             62
#define MOD_PASSE_HAUT_ALG0_STAGE0_B1_FIXPT            0xFF0C5F23
#define MOD_PASSE_HAUT_ALG0_STAGE0_B2_ADDR             63
#define MOD_PASSE_HAUT_ALG0_STAGE0_B2_FIXPT            0x0079D06E
#define MOD_PASSE_HAUT_ALG0_STAGE0_A1_ADDR             64
#define MOD_PASSE_HAUT_ALG0_STAGE0_A1_FIXPT            0x00F294EF
#define MOD_PASSE_HAUT_ALG0_STAGE0_A2_ADDR             65
#define MOD_PASSE_HAUT_ALG0_STAGE0_A2_FIXPT            0xFF8B5334
/* Module PASSE_HAUT_ANALOG - General (2nd order)*/
#define MOD_PASSE_HAUT_ANALOG_COUNT                    5
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B0_ADDR      66
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B0_FIXPT     0x0015A976
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B1_ADDR      67
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B1_FIXPT     0xFFD4AD13
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B2_ADDR      68
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_B2_FIXPT     0x0015A976
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_A1_ADDR      69
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_A1_FIXPT     0x00F294EF
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_A2_ADDR      70
#define MOD_PASSE_HAUT_ANALOG_ALG0_STAGE0_A2_FIXPT     0xFF8B5334
/* Module PASSE_HAUT_2 - General (2nd order)*/
#define MOD_PASSE_HAUT_2_COUNT                         5
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B0_ADDR           71
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B0_FIXPT          0x000085F7
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B1_ADDR           72
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B1_FIXPT          0x00010BEE
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B2_ADDR           73
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_B2_FIXPT          0x000085F7
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_A1_ADDR           74
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_A1_FIXPT          0x00F294EF
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_A2_ADDR           75
#define MOD_PASSE_HAUT_2_ALG0_STAGE0_A2_FIXPT          0xFF8B5334
/* Module PASSE_BAS_ANALOG - General (2nd order)*/
#define MOD_PASSE_BAS_ANALOG_COUNT                     5
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B0_ADDR       76
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B0_FIXPT      0x00657099
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B1_ADDR       77
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B1_FIXPT      0x00CAE132
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B2_ADDR       78
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_B2_FIXPT      0x00657099
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_A1_ADDR       79
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_A1_FIXPT      0xFF43AFBA
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_A2_ADDR       80
#define MOD_PASSE_BAS_ANALOG_ALG0_STAGE0_A2_FIXPT      0xFFA68DE2
/* Module PASSE_BAS - General (2nd order)*/
#define MOD_PASSE_BAS_COUNT                            5
#define MOD_PASSE_BAS_ALG0_STAGE0_B0_ADDR              81
#define MOD_PASSE_BAS_ALG0_STAGE0_B0_FIXPT             0x0079D06E
#define MOD_PASSE_BAS_ALG0_STAGE0_B1_ADDR              82
#define MOD_PASSE_BAS_ALG0_STAGE0_B1_FIXPT             0xFF0C5F23
#define MOD_PASSE_BAS_ALG0_STAGE0_B2_ADDR              83
#define MOD_PASSE_BAS_ALG0_STAGE0_B2_FIXPT             0x0079D06E
#define MOD_PASSE_BAS_ALG0_STAGE0_A1_ADDR              84
#define MOD_PASSE_BAS_ALG0_STAGE0_A1_FIXPT             0x00F294EF
#define MOD_PASSE_BAS_ALG0_STAGE0_A2_ADDR              85
#define MOD_PASSE_BAS_ALG0_STAGE0_A2_FIXPT             0xFF8B5334
/* Module PASSE_BAS_2 - General (2nd order)*/
#define MOD_PASSE_BAS_2_COUNT                          5
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B0_ADDR            86
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B0_FIXPT           0x000085F7
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B1_ADDR            87
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B1_FIXPT           0x00010BEE
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B2_ADDR            88
#define MOD_PASSE_BAS_2_ALG0_STAGE0_B2_FIXPT           0x000085F7
#define MOD_PASSE_BAS_2_ALG0_STAGE0_A1_ADDR            89
#define MOD_PASSE_BAS_2_ALG0_STAGE0_A1_FIXPT           0x00F294EF
#define MOD_PASSE_BAS_2_ALG0_STAGE0_A2_ADDR            90
#define MOD_PASSE_BAS_2_ALG0_STAGE0_A2_FIXPT           0xFF8B5334
/* Module Delay1 - Delay*/
#define MOD_DELAY1_COUNT                               1
#define MOD_DELAY1_DELAYAMT_ADDR                       91
#define MOD_DELAY1_DELAYAMT_FIXPT                      0x00000001
/* Module Delay1_2 - Delay*/
#define MOD_DELAY1_2_COUNT                             1
#define MOD_DELAY1_2_DELAYAMT_ADDR                     92
#define MOD_DELAY1_2_DELAYAMT_FIXPT                    0x00000001
/* Module Delay1_3 - Delay*/
#define MOD_DELAY1_3_COUNT                             1
#define MOD_DELAY1_3_DELAYAMT_ADDR                     93
#define MOD_DELAY1_3_DELAYAMT_FIXPT                    0x00000001
/* Module Vol_AanalogL - Single Volume*/
#define MOD_VOL_AANALOGL_COUNT                         1
#define MOD_VOL_AANALOGL_GAIN1940ALGNS1_ADDR           94
#define MOD_VOL_AANALOGL_GAIN1940ALGNS1_FIXPT          0x00800000
/* Module Vol_AanalogR - Single Volume*/
#define MOD_VOL_AANALOGR_COUNT                         1
#define MOD_VOL_AANALOGR_GAIN1940ALGNS2_ADDR           95
#define MOD_VOL_AANALOGR_GAIN1940ALGNS2_FIXPT          0x00800000




/* DSP Program Data */
#define PROGRAM_SIZE 5120 

#define PROGRAM_ADDR 1024 
#define PROGRAM_REGSIZE 5 
extern const uint8_t DSP_program_data[PROGRAM_SIZE];

/* DSP Parameter (Coefficient) Data */
#define PARAMETER_SIZE 4096 
#define PARAMETER_ADDR 0 
#define PARAMETER_REGSIZE 4
extern const uint8_t DSP_parameter_data[PARAMETER_SIZE];

/* Register Default - IC 1.CoreRegister */
#define CORE_REGISTER_R0_SIZE 2
#define CORE_REGISTER_R0_ADDR 0x081C
#define CORE_REGISTER_R0_REGSIZE 2
extern const uint8_t DSP_core_register_R0_data[CORE_REGISTER_R0_SIZE];

/* Register Default - IC 1.HWConFiguration */
#define HARDWARE_CONF_SIZE 24
#define HARDWARE_CONF_ADDR 0x081C
#define HARDWARE_CONF_REGSIZE 1

extern const uint8_t DSP_hardware_conf_data[HARDWARE_CONF_SIZE];

/* Register Default - IC 1.CoreRegister */
#define CORE_REGISTER_R4_SIZE 2
#define CORE_REGISTER_R4_ADDR 0x081C
#define CORE_REGISTER_R4_REGSIZE 2
extern const uint8_t DSP_core_register_R4_data[CORE_REGISTER_R4_SIZE];
