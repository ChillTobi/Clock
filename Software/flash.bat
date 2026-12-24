@echo off
rem ---------------------------------------------------------------------------
rem  Clock - flash the ATmega328P-P with the AVR Dragon over ISP (atprogram)
rem
rem  flash.bat            program Debug\Clock.hex
rem  flash.bat release    program Release\Clock.hex
rem  flash.bat fuses      write fuses only (internal 8 MHz, BOD 2.7 V)
rem  flash.bat info       read signature and fuses
rem ---------------------------------------------------------------------------
setlocal

set ATPROGRAM="C:\Program Files (x86)\Atmel\Studio\7.0\atbackend\atprogram.exe"
set TOOL=-t avrdragon -s 00A200016346 -i isp -d atmega328p
rem ISP clock must be <= F_CPU/4: 125 kHz is safe for a new chip (1 MHz).
set CLK=-cl 125khz

rem Fuses: L=0xE2 (int. RC 8 MHz, no CKDIV8), H=0xD9 (SPIEN, no bootloader),
rem        E=0xFD (BOD 2.7 V)
set FUSES=E2D9FD

set CFG=Debug
if /I "%1"=="release" set CFG=Release
if /I "%1"=="fuses"   goto fuses
if /I "%1"=="info"    goto info

set HEX=%~dp0Clock\%CFG%\Clock.hex
if not exist "%HEX%" (
    echo %HEX% not found - build the project in Atmel Studio first.
    exit /b 1
)
%ATPROGRAM% %TOOL% %CLK% program -c -fl -f "%HEX%" --format hex --verify
exit /b %errorlevel%

:fuses
%ATPROGRAM% %TOOL% %CLK% write -fs --values %FUSES% --verify
exit /b %errorlevel%

:info
%ATPROGRAM% %TOOL% %CLK% info
%ATPROGRAM% %TOOL% %CLK% read -fs --format hex
exit /b %errorlevel%
