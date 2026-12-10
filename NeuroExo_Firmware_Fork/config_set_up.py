################################################################################################################
# PURPOSE: To provide a class that will help to configure the SPI devices and GPIO's.
# BY: Lianne Sánchez-Rodríguez & José J. González-España
# INSTITUTION: University of Houston
################################################################################################################

# Libraries needed to sun the call methods and GPIO methods.
from subprocess import call
from Adafruit_BBIO import GPIO
import time
import os

# Configure the SPI pins for SPI0.
call(["config-pin","p9.28","spi_cs"])
call(["config-pin","p9.29","spi"])
call(["config-pin","p9.30","spi"])
call(["config-pin","p9.31","spi_sclk"])
call(["config-pin","p9.42","spi_cs"])

# Configure Mode 0 for IMU device which is in Chip select 1 bus 1.
# Might need to install spi-tools.
call(["spi-config", "-d", "/dev/spidev1.1", "-m", "0"])

# Set up of pin 8.7 which is used for IMU purposes as described in the documentation.
int1 = "P8_7"
GPIO.setup(int1, GPIO.OUT)
GPIO.output(int1, GPIO.LOW)

# Set up for pin 9.23 which is the reset pin for Amplifier purposes.
reset = "P9_23"
GPIO.setup(reset, GPIO.OUT)
time.sleep(0.2)

# The sequence is used to start up the amplifier.
GPIO.output(reset, GPIO.LOW)
time.sleep(1)
GPIO.output(reset, GPIO.HIGH)
time.sleep(1)
GPIO.output(reset, GPIO.LOW)
time.sleep(0.2)
GPIO.output(reset, GPIO.HIGH)
time.sleep(0.2)

# This is to set up the timezone for data collection. 
os.environ["TZ"] = "America/Chicago"