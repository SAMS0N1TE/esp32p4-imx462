# Changelog

## Unreleased

Not yet tested on hardware:

- 1280x720 at 60 fps, 2 lanes at 594 Mbps (`imx462_set_720p60()`)
- Kconfig choice for the IMX290 and IMX327 analogue init
- Kconfig choice for modules with a 37.125 MHz crystal

## 1.0.0

- 1280x960 and 1920x1080 RAW10, 2-lane MIPI-CSI
- Exposure and gain through the ESP32-P4 ISP AGC
- 20 exposure profiles: 4 metering modes x 5 EV steps
- 4 frame-length levels, up to 533 ms exposure
- HCG mode, flip and mirror, colour bar test pattern
