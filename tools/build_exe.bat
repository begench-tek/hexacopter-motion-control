@echo off
rem Build the Windows program into dist\HMC\HMC.exe.
rem Run from the project folder, with the virtual environment active:
rem     .venv\Scripts\activate
rem     tools\build_exe.bat
python -m pytest -q || exit /b 1
python -m PyInstaller --noconfirm --clean hmc.spec || exit /b 1
echo.
echo Built dist\HMC\HMC.exe. Copy the whole dist\HMC folder to test it on a PC without Python.
