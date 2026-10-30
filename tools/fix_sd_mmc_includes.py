# SD_MMC.cpp fails to find FS.h with some PlatformIO LDF setups.
Import("env")

from pathlib import Path

framework = Path(env.PioPlatform().get_package_dir("framework-arduinoespressif32"))
fs_inc = framework / "libraries" / "FS" / "src"
if fs_inc.is_dir():
    env.Append(CPPPATH=[str(fs_inc)])
