/****************************************************************************
* File Name        : Kepler_assitant_config.c
*
* Description      : This source file contains the configuration object for WWD and NLU
*
* Related Document : See README.md
*
*****************************************************************************
* Copyright 2025, Cypress Semiconductor Corporation (an Infineon company)
* All rights reserved.
*
* This software, including source code, documentation and related
* materials ("Software") is owned by Cypress Semiconductor Corporation
* or one of its affiliates ("Cypress") and is protected by and subject to
* worldwide patent protection (United States and foreign),
* United States copyright laws and international treaty provisions.
* Therefore, you may use this Software only as provided in the license
* agreement accompanying the software package from which you
* obtained this Software ("EULA").
* If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
* non-transferable license to copy, modify, and compile the Software
* source code solely for use in connection with Cypress's
* integrated circuit products.  Any reproduction, modification, translation,
* compilation, or representation of this Software except as specified
* above is prohibited without the express written permission of Cypress.
*
* Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
* EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
* WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
* reserves the right to make changes to the Software without notice. Cypress
* does not assume any liability arising out of the application or use of the
* Software or any product or circuit described in the Software. Cypress does
* not authorize its products for use in any products where a malfunction or
* failure of the Cypress product may reasonably be expected to result in
* significant property damage, injury or death ("High Risk Product"). By
* including Cypress's product in a High Risk Product, the manufacturer
* of such system or application assumes all risk of such use and in doing
* so agrees to indemnify Cypress against all liability.
*****************************************************************************/

#include "Kepler_assitant_config.h"

#include "mtb_ml.h"
#include "mtb_ml_model_16x8.h"
#include "AM_LSTM_tflm_model_int16x8.h"

#include "ifx_va_prms.h"
#include "ifx_sp_common_priv.h"

#include "Kepler_assitant_U55_WWmodel.h"
#include "Kepler_assitant_U55_CMDmodel.h"
#include "U55_NMBmodel.h"

#include "Kepler_assitant.h"
#include "Kepler_assitant_ifx_va_config_prms.h"

/* Following am_tensor_arena has been counted as part of persistent memory total size */
/* Tensor_arena buffer must be in SOCMEM and aligned by 16 which are required by U55 */
static uint8_t am_tensor_arena[AM_LSTM_ARENA_SIZE] __attribute__((aligned(16)))
                                          __attribute__((section(".cy_socmem_data")));


static int16_t data_feed_int[N_SEQ * FEATURE_BUF_SZ] __attribute__((aligned(16)));
static float mtb_ml_input_buffer[N_SEQ * FEATURE_BUF_SZ];

static float xIn[FRAME_SIZE_16K] __attribute__((section(".wwd_nlu_data3")));
static float features[FEATURE_BUF_SZ] __attribute__((section(".wwd_nlu_data4")));
static float output_scores[(N_PHONEMES + 1) * (1 + AM_LOOKBACK)] __attribute__((section(".wwd_nlu_data5")));

//common buffers
static mtb_wwd_nlu_buff_t wwd_nlu_buff =
{
    .am_model_bin = { MTB_ML_MODEL_BIN_DATA(AM_LSTM) },
    .am_model_buffer = {
        .tensor_arena = am_tensor_arena,
        .tensor_arena_size = AM_LSTM_ARENA_SIZE
    },
    .data_feed_int = data_feed_int,
    .mtb_ml_input_buffer = mtb_ml_input_buffer,
    .output_scores = output_scores,
    .xIn = xIn,
    .features = features
};

// NLU setup array
static mtb_nlu_setup_array_t nlu_setup_array =
{
    .intent_name_list = Kepler_assitant_intent_name_list,
    .variable_name_list = Kepler_assitant_variable_name_list,
    .variable_phrase_list = Kepler_assitant_variable_phrase_list,
    .unit_phrase_list = Kepler_assitant_unit_phrase_list,
    .intent_map_array = Kepler_assitant_intent_map_array,
    .intent_map_array_sizes = Kepler_assitant_intent_map_array_sizes,
    .variable_phrase_sizes = Kepler_assitant_variable_phrase_sizes,
    .unit_phrase_map_array = Kepler_assitant_unit_phrase_map_array,
    .unit_phrase_map_array_sizes = Kepler_assitant_unit_phrase_map_array_sizes,
    .NUM_UNIT_PHRASES = sizeof(Kepler_assitant_unit_phrase_list),
};

// WW config
static mtb_wwd_conf_t ww_conf = {
    .ww_params = Kepler_assitant_dfww_prms,
    .callback.cb_for_event = CY_EVENT_SOD,
    .callback.cb_function = Kepler_assitant_wake_word_callback
};

// NLU config
static mtb_nlu_config_t nlu_conf = {
    .nlu_params = Kepler_assitant_dfcmd_prms,
    .nlu_command_timeout = 5000,
};

static mtb_wwd_nlu_config_t ww_1_conf = {
    .ww_model_ptr = Kepler_assitant_WWmodeldata,
    .cmd_model_ptr = Kepler_assitant_CMDmodeldata,
    .nmb_model_ptr = NMBmodeldata,
    .wwd_nlu_buff_data = &wwd_nlu_buff,
    .sod_params = Kepler_assitant_sod_prms,
    .hpf_params = Kepler_assitant_pre_proc_hpf_prms,
    .denoise_params = Kepler_assitant_denoise_prms,
    .ww_conf = &ww_conf,
    .nlu_conf.nlu_config = &nlu_conf,
    .nlu_conf.nlu_variable_data = &nlu_setup_array,
};

mtb_wwd_nlu_config_t *Kepler_assitant_ww_nlu_configs[KEPLER_ASSITANT_NO_OF_WAKE_WORD] = {&ww_1_conf
};

char *Kepler_assitant_ww_str[KEPLER_ASSITANT_NO_OF_WAKE_WORD] = {"Hey Kepler"};

const char* Kepler_assitant_intent_name_list[KEPLER_ASSITANT_NUM_INTENTS] = {
    "SystemStatus",
    "target_screen",
    "LastEvent",
    "ThreatReport",
    "EventHistory",
    "Environment",
    "SensorHealth",
    "FindHome",
    "ShowMap",
    "DistanceTravelled",
    "Heading",
    "StealthMode",
    "GuardianMode",
    "PowerSave",
    "NormalMode",
    "lights_on_or_off",
    "volume_percent",
    "DisplayOff",
    "DisplayOn",
    "MainScreen",
    "Acknowledge",
    "Identity",
    "Capabilities",
    "MissionReport",
    "Repeat",
    "FindBeacon",
    "SetHome",
    "ActiveScan",
};

const char* Kepler_assitant_variable_name_list[KEPLER_ASSITANT_NUM_VARIABLES] = {
    "target",
    "onoroff",
    "percent_of_volume",
};

const char* Kepler_assitant_variable_phrase_list[KEPLER_ASSITANT_NUM_VARIABLE_PHRASES] = {
    "radar", "audio", "IMU", "wifi", "environment", "bluetooth", "magnetometer", "acclerometer", "gyroscope", // target
    "on", "off", // onoroff
    "", // percent_of_volume
};

const char* Kepler_assitant_unit_phrase_list[KEPLER_ASSITANT_NUM_UNIT_PHRASES] = {
    "degree", "degrees", 
    "percent", 
    "level", "levels", 
    "hour", "hours", 
    "minute", "minutes", 
    "second", "seconds", 
    "day", "days", 
    "", 
    "AM", 
    "PM", 
};

const int Kepler_assitant_intent_map_array[KEPLER_ASSITANT_INTENT_MAP_ARRAY_TOTAL_SIZE] = {
    0, 0, // SystemStatus
    0, 0, // Status report
    0, 0, // How are you
    1, 1, 0, 0, // show (radar)
    1, 1, 0, 1, // show (audio)
    1, 1, 0, 2, // show (IMU)
    1, 1, 0, 3, // show (wifi)
    1, 1, 0, 4, // show (environment)
    1, 1, 0, 5, // show (bluetooth)
    1, 1, 0, 6, // show (magnetometer)
    1, 1, 0, 7, // show (acclerometer)
    1, 1, 0, 8, // show (gyroscope)
    1, 1, 0, 0, // open (radar)
    1, 1, 0, 1, // open (audio)
    1, 1, 0, 2, // open (IMU)
    1, 1, 0, 3, // open (wifi)
    1, 1, 0, 4, // open (environment)
    1, 1, 0, 5, // open (bluetooth)
    1, 1, 0, 6, // open (magnetometer)
    1, 1, 0, 7, // open (acclerometer)
    1, 1, 0, 8, // open (gyroscope)
    2, 0, // Last alert
    2, 0, // What did you detect
    2, 0, // what happened
    3, 0, // any threats
    3, 0, // scan for dangers
    3, 0, // what is around me
    4, 0, // show history
    4, 0, // open even log
    4, 0, // recent incidents
    5, 0, // environmental report
    5, 0, // weather
    5, 0, // check temperature and humidity
    6, 0, // check sensors
    6, 0, // sensor status
    6, 0, // any system faults
    7, 0, // take me home
    7, 0, // point home
    8, 0, // show map
    8, 0, // show my route
    8, 0, // display route
    9, 0, // how far i have travelled
    9, 0, // distance travelled
    10, 0, // which direction i am facing
    11, 0, // go dark
    11, 0, // enable stealth mode
    12, 0, // watch my back
    12, 0, // enable guardian mode
    13, 0, // conserve power
    13, 0, // enable power saving
    13, 0, // low power mode
    14, 0, // activate normal mode
    14, 0, // restore systems
    15, 1, 1, 0, // lights (on)
    15, 1, 1, 1, // lights (off)
    16, 1, 2, -1, // volume <numbers0to100by10> {percent}
    17, 0, // screen off
    17, 0, // turn off display
    18, 0, // wake up
    18, 0, // screen on
    19, 0, // main screen
    19, 0, // main menu
    19, 0, // return to dashboard
    20, 0, // acknowledge alert
    20, 0, // understood
    20, 0, // dismiss warning
    21, 0, // who are you
    21, 0, // introduce yourself
    22, 0, // what can you do
    23, 0, // mission report
    23, 0, // give me a summary
    23, 0, // full mission report
    24, 0, // repeat <end-silence>
    24, 0, // say that again
    24, 0, // repeat last message
    25, 0, // find beacon
    25, 0, // locate base station
    25, 0, // search for shelter
    26, 0, // set home
    26, 0, // mark home
    27, 0, // scan  the area
    27, 0, // begin active scan
};

const int Kepler_assitant_intent_map_array_sizes[KEPLER_ASSITANT_NUM_COMMANDS] = {
    2, 2, 2, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 2, 2, 2, 2, 
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 
    2, 2, 2, 4, 4, 4, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 
    2, 2, 2, 2, 2, 2, 2, 
};

const int Kepler_assitant_variable_phrase_sizes[KEPLER_ASSITANT_NUM_VARIABLES] = {
    9, // target: (radar,audio,IMU,wifi,environment,bluetooth,magnetometer,acclerometer,gyroscope)
    2, // onoroff: (on,off)
    0, // percent_of_volume: None
};

const int Kepler_assitant_unit_phrase_map_array[KEPLER_ASSITANT_UNIT_PHRASE_MAP_ARRAY_TOTAL_SIZE] = {
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    1, 1, 2, // {percent}
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
    0, // None
};

const int Kepler_assitant_unit_phrase_map_array_sizes[KEPLER_ASSITANT_NUM_COMMANDS] = {
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 
    1, 1, 1, 1, 1, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 
    1, 1, 1, 1, 1, 1, 1, 
};



__attribute__((weak)) void Kepler_assitant_wake_word_callback(mtb_wwd_nlu_events_t event)
{

}
