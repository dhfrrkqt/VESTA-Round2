#!/bin/bash
rpicam-vid -t 0 -n --codec mjpeg --width 640 --height 480 --framerate 15 --listen -o tcp://0.0.0.0:8888
