#ifndef CONFIG_H
#define CONFIG_H

#include "car_limits.h"

/* ADC scaling */
#define ADC_FULL_SCALE_COUNTS 4095.0f

#define ADC_TPS_VREF_V      3.3f
#define ADC_TPS_V_PER_COUNT (ADC_TPS_VREF_V / ADC_FULL_SCALE_COUNTS)

#define ADC_BPS_VREF_V      5.0f
#define ADC_BPS_V_PER_COUNT (ADC_BPS_VREF_V / ADC_FULL_SCALE_COUNTS)

/* APPS calibration (V at ADC pin) */
#define TPS1_0PER   1.294f
#define TPS1_100PER 2.32f

#define TPS2_0PER   0.737f
#define TPS2_100PER 1.72f

/* APPS out-of-range thresholds (V): 0.2 V past each pedal end, so sensor
   noise at rest or full travel never trips them, while an open or shorted
   sensor (near 0 V or 3.3 V) still does */
#define TPS1_FAULT_LOW  1.09f
#define TPS1_FAULT_HIGH 2.52f

#define TPS2_FAULT_LOW  0.53f
#define TPS2_FAULT_HIGH 1.92f

/* Max APPS disagreement (FSAE T.4.2.4) */
#define APPS_TRIP_PERCENT 0.10f

/* TPS filter weight (0 = disabled) */
#define TPS_IIR_RATIO 0.0f

/* Brake pressure (BPS) and brake plausibility (BSE) */
#define BPS_SETPOINT_V 0.700f

/* BPS out-of-range thresholds (V), open or shorted sensor (T.4.3.4) */
#define BPS_FAULT_LOW  0.25f
#define BPS_FAULT_HIGH 4.75f

/* AiM MC-327 brake pressure sensor, 0.5-4.5 V = 0-2000 psi */
#define BPS_0PSI_V   0.5f
#define BPS_FULL_V   4.5f
#define BPS_FULL_PSI 2000.0f

/* 0x55C scale, finer than one ADC count (~0.6 psi) */
#define BPS_CAN_PSI_PER_BIT 0.1f

/* Brake pressure frame period (ms), 20 Hz */
#define BPS_TX_MS 50u

#define BSE_TRIP_TPS  0.25f
#define BSE_CLEAR_TPS 0.05f

/* Regen (one-pedal) enable (1 = enabled, 0 = disabled) */
#ifndef REGEN_ENABLE
#define REGEN_ENABLE 1
#endif

/* Torque map */
#define TMAP_DEADBAND_LOW  0.05f
#define TMAP_REGEN_END     0.35f
#if REGEN_ENABLE
#define TMAP_DRIVE_START   0.39f
#define TMAP_DEADBAND_HIGH 0.95f
#else
#define TMAP_DRIVE_START   TMAP_DEADBAND_LOW
#define TMAP_DEADBAND_HIGH 0.95f
#endif

/* Max torque limit (0.1 Nm) */
#define TORQUE_LIMIT_NM_X10 2200u

/* The BMS's discharge power limit to torque: DPL * DRIVE_EFFICIENCY over the motor
   speed, floored at TORQUE_W_MIN_RAD_S (2141 rpm, the old floor). A fixed,
   conservative efficiency; never the pack voltage. */
#define DRIVE_EFFICIENCY   0.92f
#define TORQUE_W_MIN_RAD_S 224.24f
#define RPM_TO_RAD_S       (2.0f * 3.14159265f / 60.0f)

#define TORQUE_HIGH_SPEED_RPM    6000u
#define TORQUE_HIGH_SPEED_NM_X10 300.0f

/* Ready to drive */
#define RTD_TIMEOUT_MS 1800
#define RTD_BUZZER_MS 1500

/* Inverter disable debounce: fault must persist this long (ms) */
#define DISABLE_DEBOUNCE_MS 50u

#define MOTOR_SPEED_TIMEOUT_MS 200u

/* The BMS's 0x203 limits older than this are stale: limp */
#define BMS_LIMITS_STALE_MS 100u

/* CAN IDs */
#define CAN_ID_RX_INVERTER_STATE 0x0AA
#define CAN_ID_RX_MOTOR_SPEED    0x0A5
#define CAN_ID_RX_BMS_LIMITS     CAR_LIMITS_ID

#define CAN_ID_TX_INVERTER_CMD 0x0C0
#define CAN_ID_TX_DEBUG        0x555
#define CAN_ID_TX_RTD          0x556
#define CAN_ID_TX_LOOP         0x558 /* LVCU_Loop: worst loop period (ms) [7] */
#define CAN_ID_TX_LIMITS       0x55A /* LVCU_Limits, control_pack_limits */
#define CAN_ID_TX_BPS          0x55C

#define CAN_BPS_DLC 5

#define CAN_STID_MASK_HIGH 0xFFE0
#define CAN_STID_MASK_LOW  0x0004

#define CAN_HEARTBEAT_MASK 0x0F

/* Why the ECU last reset, 0x556 byte 1 */
#define RESET_CAUSE_PIN  0x01
#define RESET_CAUSE_POR  0x02
#define RESET_CAUSE_SOFT 0x04 /* Error_Handler */
#define RESET_CAUSE_IWDG 0x08

#endif /* CONFIG_H */
