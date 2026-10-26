"""Disable Helix AAC-SBR in ESP8266Audio — CYD lacks DRAM for ~50KB SBR state."""
Import("env")  # noqa: F821 — PlatformIO injects this

from pathlib import Path

lib = Path(env["PROJECT_LIBDEPS_DIR"]) / env["PIOENV"] / "ESP8266Audio" / "src" / "libhelix-aac" / "aaccommon.h"
if not lib.is_file():
    print("patch_aac_no_sbr: aaccommon.h not found, skip")
else:
    text = lib.read_text(encoding="utf-8")
    old = "#ifndef ESP8266\n  #define AAC_ENABLE_SBR 1 \n#endif"
    new = (
        "#ifndef ESP8266\n"
        "  /* CYD-SSTV: SBR needs ~50KB contiguous heap; decode AAC-LC core only. */\n"
        "  /* #define AAC_ENABLE_SBR 1 */\n"
        "#endif"
    )
    if old in text:
        lib.write_text(text.replace(old, new), encoding="utf-8")
        print("patch_aac_no_sbr: disabled AAC_ENABLE_SBR")
    elif "CYD-SSTV: SBR" in text:
        print("patch_aac_no_sbr: already applied")
    else:
        print("patch_aac_no_sbr: unexpected aaccommon.h, not patched")
