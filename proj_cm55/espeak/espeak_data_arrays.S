    .section .rodata.espeak_data, "a", %progbits

    .macro ESPEAK_BLOB name, path
    .align 2
    .global espeak_data_\name
    .global espeak_data_\name\()_len
espeak_data_\name:
    .incbin "\path"
1:
    .align 2
espeak_data_\name\()_len:
    .word (1b - espeak_data_\name)
    .endm

    ESPEAK_BLOB phontab,     "espeak/data/phontab"
    ESPEAK_BLOB phonindex,   "espeak/data/phonindex"
    ESPEAK_BLOB phondata,    "espeak/data/phondata"
    ESPEAK_BLOB intonations, "espeak/data/intonations"
    ESPEAK_BLOB en_dict,     "espeak/data/en_dict"
    ESPEAK_BLOB lang_en,     "espeak/data/lang_en"
    ESPEAK_BLOB voice_m3,    "espeak/data/voice_m3"
