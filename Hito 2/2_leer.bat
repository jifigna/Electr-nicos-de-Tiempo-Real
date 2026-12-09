@echo off
cd /d "%~dp0"
set /p NOMBRE=Nombre de la medida (quieta, golpes, agitar, pilas): 
echo ===== %NOMBRE% %date% %time% >> medidas.txt
"C:\ST\STM32CubeIDE_2.1.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.400.202601091506\tools\bin\STM32_Programmer_CLI.exe" -c port=SWD mode=HOTPLUG -r32 0x20000000 0x300 >> medidas.txt 2>&1
echo ===== FIN %NOMBRE% >> medidas.txt
echo Listo, guardado en medidas.txt
pause
