#ifndef ESPEAK_NG_CONFIG_H
#define ESPEAK_NG_CONFIG_H

#define HAVE_MKSTEMP 0
#define HAVE_NBTOOL_CONFIG_H 0
#define HAVE_DECL_OPTRESET 0
#define HAVE_SYS_ENDIAN_H 0
#define HAVE_ISWBLANK 1

#define USE_ASYNC 0
#define USE_KLATT 1
#define USE_LIBPCAUDIO 0
#define USE_LIBSONIC 0
#define USE_MBROLA 0
#define USE_SPEECHPLAYER 0

#define PACKAGE_VERSION "1.52-dev"
#define PATH_ESPEAK_DATA "/espeak-ng-data"
#define LIBESPEAK_NG_EXPORT 1

#ifndef ESPEAK_PORT_IMPL
#include "espeak_port.h"
#endif

#endif /* ESPEAK_NG_CONFIG_H */
