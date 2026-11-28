@echo off
rem ESP32-WROOM with MAX98357A for TX audio. Separate build folder and sdkconfig.
rem Usage:  max98357.bat build
rem         max98357.bat -p COM5 flash monitor
call "%~dp0idf_env.bat" -B build_max -D SDKCONFIG=sdkconfig.max -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.wroom;sdkconfig.defaults.max98357" %*
