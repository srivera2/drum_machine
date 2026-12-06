# main/            startup + LVGL glue (main.cpp)
# main/display/    LilyGo display example code (board pins, LCD/AMOLED/touch/PMU drivers)
# main/drum/       drum machine: app, sequencer, audio engine, I/O calibration
# main/drum/hardware/  front-panel and SD card drivers
# main/tests/      standalone test programs, not built
idf_component_register(
    SRC_DIRS "." "display" "drum" "drum/hardware"
    INCLUDE_DIRS "." "display" "drum" "drum/hardware")
