@echo off
cd /d "%~dp0"
echo Grabando MIVRT_Hito2.elf en la placa...
"C:\ST\STM32CubeIDE_2.1.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.400.202601091506\tools\bin\STM32_Programmer_CLI.exe" -c port=SWD mode=UR -d "Debug\MIVRT_Hito2.elf" -v -rst > grabar_log.txt 2>&1
type grabar_log.txt
echo.
echo Si arriba dice "File download complete" y "Verification...OK", la placa ya esta corriendo.
pause
