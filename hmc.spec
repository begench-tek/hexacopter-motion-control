# PyInstaller recipe for the Windows program. Build on Windows with
#     tools\build_exe.bat
# The result is the folder dist\HMC with HMC.exe and the Qt libraries.
# A folder starts faster than a single-file .exe and is easier to check.

a = Analysis(
    ["main.py"],
    pathex=[],
    binaries=[],
    datas=[],
    hiddenimports=["hmc.view", "hmc.fpv"],
    excludes=["matplotlib", "numpy", "tkinter", "pytest", "PyInstaller"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="HMC",
    console=False,
    upx=False,
)
coll = COLLECT(exe, a.binaries, a.datas, name="HMC", upx=False)
