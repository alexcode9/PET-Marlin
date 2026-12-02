/**
 * PET bottle filament puller — machine configuration.
 *
 * Included twice:
 *   1. At the end of Configuration.h
 *   2. At the end of Configuration_adv.h
 *
 * Edit this file. Do not scatter puller settings through the rest of Marlin.
 * Nothing in here has been validated on the assembled machine.
 *
 * Confirm before flashing or powering the heater cartridge:
 *   - PET_THERMISTOR_TYPE matches the sensor on T0
 *   - PET_E0_DRIVER_TYPE matches the driver on the E0 socket
 *   - The supply voltage matches the heater cartridge
 *   - The LCD option matches the panel plugged into EXP1/EXP2
 * The heater stays off until someone confirms that on the LCD.
 *
 * Do not use #pragma once. This header is included twice on purpose.
 */

#ifndef PET_PULLER_PHASE1
#define PET_PULLER_PHASE1

#define PET_PULLER 1

// ---------------------------------------------------------------------------
// Hardware that must be confirmed. These are compile-time placeholders.
// ---------------------------------------------------------------------------

// Marlin thermistor table number. 1 is the 100k EPCOS table commonly shipped
// with RAMPS kits. It is NOT a measurement of the sensor on this machine.
// Wrong table + confirmation = wrong temperature and a possible heater fire.
#define PET_THERMISTOR_TYPE 1

// The pull motor is plugged into the RAMPS X driver socket, not E0.
// A4988 is the historical RAMPS default. DRV8825 needs a longer step pulse.
// Current on A4988/DRV8825 is the module potentiometer, not a firmware value.
#define PET_E0_DRIVER_TYPE A4988
#define PET_E0_DRIVER_LABEL "A4988"

// Select the panel that is actually plugged in. Exactly one.
// Confirmed on this machine: 20x4 character LCD (RepRapDiscount Smart Controller).
//#define PET_LCD_FULL_GRAPHIC
#define PET_LCD_SMART_20X4
//#define PET_LCD_CR10_STOCK

#if defined(PET_LCD_FULL_GRAPHIC) + defined(PET_LCD_SMART_20X4) + defined(PET_LCD_CR10_STOCK) != 1
  #error "Select exactly one PET LCD option in pet_puller_config.h."
#endif

// ---------------------------------------------------------------------------
// Motion and temperature placeholders. Not validated process setpoints.
// ---------------------------------------------------------------------------

// Uncalibrated steps/mm. Calibrate before trusting mm/min. See the README.
#define PET_DEFAULT_STEPS_PER_MM 100

// Gentle acceleration for the X pull motor (mm/s^2).
#define PET_DEFAULT_ACCEL_MM_S2 100

// Speed cap until the mechanics are proven. mm/min. Runtime menu can raise
// this up to PET_ABSOLUTE_MAX_MM_MIN.
#define PET_DEFAULT_MAX_MM_MIN 300
#define PET_ABSOLUTE_MAX_MM_MIN 1200

// Slowest non-zero pull command. Kept above Marlin's minimum planner speed.
#define PET_MIN_RUN_MM_MIN 5

// Used when Start Pulling is pressed while speed is still 0.
#define PET_START_SPEED_MM_MIN 60

// Marlin's extruder cold floor. The pull motor is on X, so this does not
// gate the motor. It stays in place so a host G1 E still cannot cold-extrude.
#define PET_EXTRUDE_MINTEMP 170

// Runtime defaults. Target 0 means the heater is off.
// Minimum safe temperature defaults to the cold-extrusion floor. Raise it
// on the machine to the lowest temperature at which pulling should continue.
#define PET_DEFAULT_PRESET_C 0
#define PET_DEFAULT_MIN_SAFE_C 170
#define PET_DEFAULT_WINDOW_C 5
#define PET_DEFAULT_HYSTERESIS_C 3
#define PET_DEFAULT_SPEED_MM_MIN 0

// Menu floor for M303. Not a suggested operating temperature.
#define PET_DEFAULT_AUTOTUNE_C 150

// Planner queue. Short segments keep speed changes responsive without
// letting the block buffer grow without bound.
#define PET_QUEUE_DEPTH 3
#define PET_SEGMENT_MS 200

// EEPROM slot above Marlin's settings block. Checked again at runtime.
#define PET_EEPROM_BASE 3584

#if MOTHERBOARD != BOARD_RAMPS_14_EFB
  #error "This puller firmware expects BOARD_RAMPS_14_EFB (hotend MOSFET on D10)."
#endif

#undef STRING_CONFIG_H_AUTHOR
#define STRING_CONFIG_H_AUTHOR "(PET Puller, uncalibrated)"

#define CUSTOM_MACHINE_NAME "PET Puller"

#undef TEMP_SENSOR_0
#define TEMP_SENSOR_0 PET_THERMISTOR_TYPE

#undef TEMP_SENSOR_BED
#define TEMP_SENSOR_BED 0

#undef THERMAL_PROTECTION_BED
#undef THERMAL_PROTECTION_CHAMBER
#undef THERMAL_PROTECTION_COOLER

#undef E0_DRIVER_TYPE
#define E0_DRIVER_TYPE PET_E0_DRIVER_TYPE

#undef X_DRIVER_TYPE
#define X_DRIVER_TYPE PET_E0_DRIVER_TYPE

#undef EXTRUDE_MINTEMP
#define EXTRUDE_MINTEMP PET_EXTRUDE_MINTEMP

#undef DEFAULT_AXIS_STEPS_PER_UNIT
#define DEFAULT_AXIS_STEPS_PER_UNIT { PET_DEFAULT_STEPS_PER_MM, 80, 400, 100 }

#undef DEFAULT_MAX_FEEDRATE
#define DEFAULT_MAX_FEEDRATE { 20, 5, 1, 5 }

#undef DEFAULT_MAX_ACCELERATION
#define DEFAULT_MAX_ACCELERATION { PET_DEFAULT_ACCEL_MM_S2, 100, 100, 100 }

#undef DEFAULT_ACCELERATION
#define DEFAULT_ACCELERATION PET_DEFAULT_ACCEL_MM_S2

#undef DEFAULT_RETRACT_ACCELERATION
#define DEFAULT_RETRACT_ACCELERATION PET_DEFAULT_ACCEL_MM_S2

#undef DEFAULT_TRAVEL_ACCELERATION
#define DEFAULT_TRAVEL_ACCELERATION PET_DEFAULT_ACCEL_MM_S2

#undef PREHEAT_1_LABEL
#define PREHEAT_1_LABEL "Tune"
#undef PREHEAT_1_TEMP_HOTEND
#define PREHEAT_1_TEMP_HOTEND 150
#undef PREHEAT_1_TEMP_BED
#define PREHEAT_1_TEMP_BED 0

#undef PREHEAT_2_LABEL
#define PREHEAT_2_LABEL "Tune2"
#undef PREHEAT_2_TEMP_HOTEND
#define PREHEAT_2_TEMP_HOTEND 150
#undef PREHEAT_2_TEMP_BED
#define PREHEAT_2_TEMP_BED 0

// Y and Z have no motors. X is the pull motor and is enabled only while pulling.
#define DISABLE_Y
#define DISABLE_Z

// No carriage, so X travel limits must not clip the continuous pull.
#undef MIN_SOFTWARE_ENDSTOP_X
#undef MAX_SOFTWARE_ENDSTOP_X
#define DISABLE_REDUCED_ACCURACY_WARNING

// X-min is a filament switch, not a carriage endstop. It stays pushed while
// PET is present. Releasing it turns the heater off and stops the pull.
// Putting PET back does not resume; Start Pulling is required again.
// A stock RAMPS NC switch with X_MIN_ENDSTOP_INVERTING false reads as
// triggered while pushed. Set this to 0 if the held switch reads the other way.
#define PET_PRESENT_WHEN_TRIGGERED 1
#define PET_FILAMENT_DEBOUNCE_MS 200

#define EEPROM_SETTINGS
#define EEPROM_AUTO_INIT

#define PID_EDIT_MENU
#define PID_AUTOTUNE_MENU

// No kill button on this machine. The 20x4 EXP2 pin floats active and
// Marlin treats that as a held kill switch.
#define KILL_PIN -1

// RAMPS fan MOSFET D9 is unused. Soft PWM keeps it off Timer 2.
#define FAN_SOFT_PWM

#undef SHOW_BOOTSCREEN

// Short E segments should keep their programmed feedrate.
#undef JD_HANDLE_SMALL_SEGMENTS

#if defined(PET_LCD_FULL_GRAPHIC)
  #define REPRAP_DISCOUNT_FULL_GRAPHIC_SMART_CONTROLLER
#elif defined(PET_LCD_SMART_20X4)
  #define REPRAP_DISCOUNT_SMART_CONTROLLER
  // Reversed RAMPS smart adapter. The LCD data pins match the normal map.
  // The buzzer is D33 (held low; a pull-up on it sounds continuously).
  // The knob is the other pair: D37 and D35, click on D31.
  // RRD names BTN_EN1 = EXP2_03 and BTN_EN2 = EXP2_05.
  #define BEEPER_PIN -1
  #define ENCODER_PULSES_PER_STEP 4
  #define ENCODER_STEPS_PER_MENU_ITEM 1
  #define EXP1_01_PIN 33
  #define EXP1_02_PIN 31
  #define EXP1_03_PIN 17
  #define EXP1_04_PIN 16
  #define EXP1_05_PIN 23
  #define EXP1_06_PIN 25
  #define EXP1_07_PIN 27
  #define EXP1_08_PIN 29
  #define EXP2_01_PIN 50
  #define EXP2_02_PIN 52
  #define EXP2_03_PIN 37
  #define EXP2_04_PIN 53
  #define EXP2_05_PIN 35
  #define EXP2_06_PIN 51
  #define EXP2_07_PIN 49
  #define EXP2_08_PIN 41
#elif defined(PET_LCD_CR10_STOCK)
  #define CR10_STOCKDISPLAY
#endif

// Uncomment if the installed encoder turns the wrong way.
//#define REVERSE_ENCODER_DIRECTION
//#define REVERSE_MENU_DIRECTION

#else  // second include, from Configuration_adv.h
#ifndef PET_PULLER_PHASE2
#define PET_PULLER_PHASE2

// Arcs and the print-buffer slowdown fight a deliberately shallow queue.
#undef ARC_SUPPORT
#undef SLOWDOWN

// Do not drop the pull motor because the planner paused between segments.
#undef DISABLE_IDLE_X
#undef DISABLE_IDLE_E
#undef DEFAULT_STEPPER_TIMEOUT_SEC
#define DEFAULT_STEPPER_TIMEOUT_SEC 0

// The operating screen owns the encoder. Feedrate-percent mode would steal it.
#undef ULTIPANEL_FEEDMULTIPLY

#undef LCD_TIMEOUT_TO_STATUS
#define LCD_TIMEOUT_TO_STATUS 20000

#define STATUS_MESSAGE_TIMEOUT_SEC 8

#define EMERGENCY_PARSER
#define NO_VOLUMETRICS

#endif
#endif
