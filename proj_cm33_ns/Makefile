################################################################################
# \file Makefile
# \version 1.0
#
# \brief
# Makefile for configuring the Cortex-M33 Non-Secure core project
#
################################################################################

include ../common.mk

################################################################################
# Basic Configuration
################################################################################

APPNAME=proj_cm33_ns
VERBOSE=

################################################################################
# Advanced Configuration
################################################################################

COMPONENTS+=FREERTOS RTOS_AWARE WICED_BLE LWIP MBEDTLS BMM350_I3C

DISABLE_COMPONENTS=

CORE=CM33
CORE_NAME=CM33_0

SOURCES+=

INCLUDES+=../bsps/TARGET_APP_KIT_PSE84_AI/bluetooth configs ../common_ui ../proj_cm55/va/Kepler_assitant

MBEDTLSFLAGS = MBEDTLS_USER_CONFIG_FILE='"configs/mbedtls_user_config.h"'
DEFINES+=$(MBEDTLSFLAGS) CYBSP_WIFI_CAPABLE CY_RETARGET_IO_CONVERT_LF_TO_CRLF CY_RTOS_AWARE USE_KIT_PSE84_AI
DEFINES+=IFX_TF_PSA IFX_TF_PSA_CRYPTO
DEFINES+=TF_PSA_CRYPTO_CONFIG_FILE='"configs/tf_psa_crypto_config.h"'
DEFINES+=TF_PSA_CRYPTO_USER_CONFIG_FILE='"configs/tf_psa_crypto_user_config.h"'

# Components for fusion mode
ifeq ($(strip $(CONFIG_APP_MODE)),ENABLE_FUSION)
COMPONENTS+=BSXLITE
SEARCH+=../COMPONENT_BSXLITE
endif

VFP_SELECT+=

# -O2 gives smooth 3D sphere, volumetric audio FFT, and auto-graph rendering
CFLAGS+=-O2
CXXFLAGS+=
ASFLAGS+=
LDFLAGS+=
LDLIBS+=
LINKER_SCRIPT=

# Required workaround so BMM350 stays in I3C mode after soft-reset
PREBUILD=$(SEARCH_sensor-orientation-bmm350)/COMPONENT_BMM350_I3C/bmm350_fix.bash "$(SEARCH_BMM350_SensorAPI)/bmm350.c"
POSTBUILD=

################################################################################
# Paths
################################################################################

CY_APP_PATH=
CY_GETLIBS_SHARED_PATH=../..
CY_GETLIBS_SHARED_NAME=mtb_shared

include $(CY_TOOLS_DIR)/make/start.mk