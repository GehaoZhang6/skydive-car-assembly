@echo off
rem Start the car-assembly simulation and its web panel.
rem   run_sim.bat                       one wheel, seed 0, panel on this computer only
rem   run_sim.bat --task upright_wheel
rem   run_sim.bat --task full --seed 3
rem   run_sim.bat --host 0.0.0.0        panel reachable from another computer (e.g. a Mac running Skydive)
rem Isaac Sim's Python: set ISAAC_PY if it is not C:\isim\env\python.exe
cd /d "%~dp0"
set OMNI_KIT_ACCEPT_EULA=YES
if "%ISAAC_PY%"=="" set "ISAAC_PY=C:\isim\env\python.exe"
"%ISAAC_PY%" run_sim.py %*
