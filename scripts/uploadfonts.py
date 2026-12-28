#!/usr/bin/env python3
import os
import sys
import esptool

if len(sys.argv) < 3:
    print("Usage: uploadfonts <font.bin> <partition.csv>")
    sys.exit(1)

fontbin = sys.argv[1]
partition = sys.argv[2]

offset = None
with open(partition, "r") as f:
    for line in f:
        if line.startswith("fonts"):
            offset = line.split(",")[3].strip()
            break

if not offset:
    print("No fonts partition in", partition)
    sys.exit(1)

chip = "esp32s3" if "gsnext-h" in fontbin.replace("\\", "/") else "esp32"
print("Using offset", offset, "file", fontbin, "chip", chip)

sys._argv = sys.argv[:]
sys.argv = [
    sys._argv[0],
    "--chip", chip,
    "--baud", "921600",
    "--before", "default_reset",
    "--after", "hard_reset",
    "write_flash", "-z",
    "--flash_mode", "dio",
    "--flash_freq", "80m",
    "--flash_size", "detect",
    offset,
    fontbin,
]
esptool.main()
