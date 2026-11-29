# PlatformIO extra script: flash the ESP-SR speech models (srmodels.bin) into the
# "model" partition together with the firmware on every `pio run -t upload`.
#
# Set `custom_sr_model_flash = no` in the env to skip it after the first upload
# (saves ~15 s per upload; the model partition is not touched by app uploads).
import csv
import os

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)


def _find_model_offset(partitions_csv):
    with open(partitions_csv, newline="") as fp:
        for row in csv.reader(fp):
            if not row or row[0].strip().startswith("#"):
                continue
            cols = [c.strip() for c in row]
            if cols[0] == "model":
                return cols[3]
    return None


flag = env.GetProjectOption("custom_sr_model_flash", "yes").strip().lower()  # noqa: F821
if flag in ("1", "yes", "true", "on"):
    platform = env.PioPlatform()  # noqa: F821
    libs_dir = platform.get_package_dir("framework-arduinoespressif32-esp32s3-libs")
    model_bin = os.path.join(libs_dir or "", "esp_sr", "srmodels.bin")

    partitions = os.path.join(
        env.subst("$PROJECT_DIR"),  # noqa: F821
        env.GetProjectOption("board_build.partitions"),  # noqa: F821
    )
    offset = _find_model_offset(partitions)

    if not libs_dir or not os.path.isfile(model_bin):
        print("[sr_model] WARNING: srmodels.bin not found; speech recognition will not work")
    elif not offset:
        print("[sr_model] WARNING: no 'model' partition in %s" % partitions)
    else:
        env.Append(FLASH_EXTRA_IMAGES=[(offset, model_bin)])  # noqa: F821
        print("[sr_model] Will flash %s @ %s" % (model_bin, offset))
