#ifndef APP_KEPLER_ASSITANT_h
#define APP_KEPLER_ASSITANT_h

#include "Kepler_assitant.h"

#define  KEPLER_ASSITANT_INTENT_SystemStatus               0x0
#define  KEPLER_ASSITANT_INTENT_target_screen              0x1
#define  KEPLER_ASSITANT_INTENT_LastEvent                  0x2
#define  KEPLER_ASSITANT_INTENT_ThreatReport               0x3
#define  KEPLER_ASSITANT_INTENT_EventHistory               0x4
#define  KEPLER_ASSITANT_INTENT_Environment                0x5
#define  KEPLER_ASSITANT_INTENT_SensorHealth               0x6
#define  KEPLER_ASSITANT_INTENT_FindHome                   0x7
#define  KEPLER_ASSITANT_INTENT_ShowMap                    0x8
#define  KEPLER_ASSITANT_INTENT_DistanceTravelled          0x9
#define  KEPLER_ASSITANT_INTENT_Heading                    0xa
#define  KEPLER_ASSITANT_INTENT_StealthMode                0xb
#define  KEPLER_ASSITANT_INTENT_GuardianMode               0xc
#define  KEPLER_ASSITANT_INTENT_PowerSave                  0xd
#define  KEPLER_ASSITANT_INTENT_NormalMode                 0xe
#define  KEPLER_ASSITANT_INTENT_lights_on_or_off           0xf
#define  KEPLER_ASSITANT_INTENT_volume_percent             0x10
#define  KEPLER_ASSITANT_INTENT_DisplayOff                 0x11
#define  KEPLER_ASSITANT_INTENT_DisplayOn                  0x12
#define  KEPLER_ASSITANT_INTENT_MainScreen                 0x13
#define  KEPLER_ASSITANT_INTENT_Acknowledge                0x14
#define  KEPLER_ASSITANT_INTENT_Identity                   0x15
#define  KEPLER_ASSITANT_INTENT_Capabilities               0x16
#define  KEPLER_ASSITANT_INTENT_MissionReport              0x17
#define  KEPLER_ASSITANT_INTENT_Repeat                     0x18
#define  KEPLER_ASSITANT_INTENT_FindBeacon                 0x19
#define  KEPLER_ASSITANT_INTENT_SetHome                    0x1a
#define  KEPLER_ASSITANT_INTENT_ActiveScan                 0x1b

#define  KEPLER_ASSITANT_VARIABLE_target_radar                 0x0
#define  KEPLER_ASSITANT_VARIABLE_target_audio                 0x1
#define  KEPLER_ASSITANT_VARIABLE_target_IMU                   0x2
#define  KEPLER_ASSITANT_VARIABLE_target_wifi                  0x3
#define  KEPLER_ASSITANT_VARIABLE_target_environment           0x4
#define  KEPLER_ASSITANT_VARIABLE_target_bluetooth             0x5
#define  KEPLER_ASSITANT_VARIABLE_target_magnetometer          0x6
#define  KEPLER_ASSITANT_VARIABLE_target_acclerometer          0x7
#define  KEPLER_ASSITANT_VARIABLE_target_gyroscope             0x8
#define  KEPLER_ASSITANT_VARIABLE_onoroff_on                   0x9
#define  KEPLER_ASSITANT_VARIABLE_onoroff_off                  0xa
#define  KEPLER_ASSITANT_VARIABLE_percent_of_volume_           0xb

#define  KEPLER_ASSITANT_UNIT_degree                     0x0
#define  KEPLER_ASSITANT_UNIT_degrees                    0x1
#define  KEPLER_ASSITANT_UNIT_percent                    0x2
#define  KEPLER_ASSITANT_UNIT_level                      0x3
#define  KEPLER_ASSITANT_UNIT_levels                     0x4
#define  KEPLER_ASSITANT_UNIT_hour                       0x5
#define  KEPLER_ASSITANT_UNIT_hours                      0x6
#define  KEPLER_ASSITANT_UNIT_minute                     0x7
#define  KEPLER_ASSITANT_UNIT_minutes                    0x8
#define  KEPLER_ASSITANT_UNIT_second                     0x9
#define  KEPLER_ASSITANT_UNIT_seconds                    0xa
#define  KEPLER_ASSITANT_UNIT_day                        0xb
#define  KEPLER_ASSITANT_UNIT_days                       0xc
#define  KEPLER_ASSITANT_UNIT_                           0xd
#define  KEPLER_ASSITANT_UNIT_AM                         0xe
#define  KEPLER_ASSITANT_UNIT_PM                         0xf

#endif // APP_KEPLER_ASSITANT_h
