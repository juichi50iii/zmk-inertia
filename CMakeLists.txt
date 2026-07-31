zephyr_library()

zephyr_library_sources_ifdef(
    CONFIG_ZMK_INERTIA
    src/input_processor_inertia.c
)