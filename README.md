# Capture program using V4L2 on a Raspberry Pi.

A V4L2 capture program for the Raspberry Pi Camera Module 2 (Sony IMX219).
Basically a very dumb-down `rpicam-still`. Wrote it for myself.

Streams RAW10 Bayer through an mmap'd DMA buffer pool, and writes a frame.
Also do configuration, so a dumb-down `v4l2-ctl` also.

![](docs/img/cover.jpg)

*All you need: a Pi 4, the Camera Module 2 on the end of a CSI ribbon ... and a rubber band :P.*

## Requirement

* Needs membership of the `video` group, or `sudo`.
* C++ compiler and runtime.
* My Pi was flashed with 6.12.

## Build and run

```bash
g++ -std=c++20 -Wall -Wextra -Wpedantic -Wconversion -Werror my_capture.cpp -o capture

# default values are /dev/video0, 1 frame, 'frame.raw' as output.
./capture
# below produce 100 frames.
./capture /dev/video0 100 frame.raw
# another example
./capture --size 640x480 --hflip 1 --vflip 1
```

Capture and develop in one go, if the [ISP](https://github.com/MajesticGreenBean/isp) is built next door:

```bash
./capture_and_process.sh              # capture 1 frame, run it through the ISP
./capture_and_process.sh -n 5 -k 4600 # 5 frames, tell the ISP the illuminant
./capture_and_process.sh -h           # the rest of the flags
```

Assumes both repos are checked out side by side. Paths are overridable —
`ISP=/somewhere/isp ./capture_and_process.sh`.

| flag | |
|---|---|
| `--subdev <path>` | sensor subdev node (default `/dev/v4l-subdev0`) |
| `--pad <n>` | sensor source pad (default 0) |
| `--size <WxH>` | requested geometry (default 640x480) |
| `--hflip <0\|1>` `--vflip <0\|1>` | flips, always applied (default 1) |

## Some guarantees.

**The Bayer order is read from the sensor, never assumed.** All 4 10-bit packed Bayer
FOURCCs (`pBAA`, `pGAA`, `pgAA`, `pRAA`) have byte-for-byte identical layouts, no way fail it. 
The program asks the subdev what it is emitting and labels the node to match.

Flips decide the ordering too:
```
no flip  B G / G R  BGGR      HFLIP  G B / R G  GBRG
VFLIP    G R / B G  GRBG      both   R G / G B  RGGB
```
The program forces set flips so stuffs are reproducible.

**Stride is read, not computed.**. A warning prints when the stride isn't following packed convention.

## Future stuffs?
- We can look into an auto-exposure loop now that it can link up with the isp project.
