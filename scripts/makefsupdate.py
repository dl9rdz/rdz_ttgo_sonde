#!/usr/bin/env python3
from os import listdir
import sys

path = sys.argv[1]

# create update.fs.bin with content:
# filename size CR LF
# data for filename ...
#
# Only top-level web assets (never config/screens *.txt).
#
# Web files that no longer exist are sent with size 0: the device deletes them.
# Older firmware overwrites them with an empty file instead (deleted by the next update),
# so keep names in REMOVED_FILES.

WEB_EXTS = ('.js', '.html', '.css', '.json', '.png', '.svg', '.ico')
REMOVED_FILES = ('cfg.js', 'rdz.js', 'decoder.js', 'decoder.html', 'map.html', 'style.css', 'sdfiles.html')

files = listdir(path)
files = list(filter(lambda x: x.endswith(WEB_EXTS), files))
for f in files:
  with open(path+"/"+f,"rb") as myf:
    data=myf.read(-1)
  head = str.encode(f + " " + str(len(data)) + "\r\n")
  sys.stdout.buffer.write(head)
  sys.stdout.buffer.write(data)
for f in REMOVED_FILES:
  if f not in files:
    sys.stdout.buffer.write(str.encode(f + " 0\r\n"))
