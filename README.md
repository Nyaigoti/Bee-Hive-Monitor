# Beehive Monitoring System

This project is an ESP32-based beehive monitoring system designed to track environmental conditions within a beehive. It measures temperature, humidity, and battery levels, transmitting the data to a remote MQTT broker via GPRS using a SIM800L module.

## Features

- **Environmental Monitoring:** Uses an AM2305 sensor to measure temperature and humidity.
- **Power Management:** 
  - Monitors battery voltage and percentage via a voltage divider.
  - Utilizes ESP32 deep sleep to conserve power between measurements.
- **Offline Buffering:** Stores measurements in RTC memory (survives deep sleep) and transmits only when the buffer is full or a transmission interval is reached.
- **Network Optimization:** 
  - Connects to GPRS/MQTT only when transmitting data.
  - Updates the latest data point with current network signal strength before transmission.
- **Reliability:** Integrated Watchdog Timer (WDT) and automatic system reset handling.

## Hardware Requirements

- **Microcontroller:** ESP32
- **GSM Module:** SIM800L 
- **Sensor:** AM2305 (or compatible DHT22 sensor)
- **Power Supply:** Li-Ion/Li-Po Battery
