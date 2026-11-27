#!/usr/bin/env python3
"""Receive definitions used by carrot-wip f902de981 on the camera-SCC Sorento."""


def generate():
  header = """ SG_ CHECKSUM : 0|16@1+ (1,0) [0|65535] "" XXX
 SG_ COUNTER : 16|8@1+ (1,0) [0|255] "" XXX
"""
  messages = [f"""VERSION ""
NS_ :
BS_:
BU_: CAMERA RADAR XXX

BO_ 416 SCC_CONTROL: 32 CAMERA
{header} SG_ ACC_ObjDist : 24|11@1+ (0.1,0) [0|204.7] "m" XXX
 SG_ ACC_ObjRelSpd : 35|12@1+ (0.1,-170) [-170|239.5] "m/s" XXX
"""]
  for address in range(0x3A5, 0x3C5):
    messages.append(f"""BO_ {address} RADAR_TRACK_{address:x}: 24 RADAR
{header} SG_ VALID_CNT : 47|8@0+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 63|13@1+ (0.05,0) [0|409.55] "m" XXX
 SG_ LAT_DIST : 76|12@1- (0.05,0) [-102.4|102.35] "m" XXX
 SG_ REL_SPEED : 88|14@1- (0.01,0) [-81.92|81.91] "m/s" XXX
""")
  return {"hyundai_canfd_sorento.dbc": "\n".join(messages)}
