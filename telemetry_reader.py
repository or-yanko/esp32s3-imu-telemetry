#!/usr/bin/env python3
"""Host-side binary telemetry receiver and stream diagnostics for the ESP32 IMU."""

import argparse
import struct
import sys
import time

import serial
import serial.tools.list_ports
