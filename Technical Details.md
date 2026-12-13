# Technical Details

## Goals:

- Fire detection and Headcount - Nodes
- Distributed processing - Servers
- Communication to Emergency personnel
- Fail-Safe: Recover from loss of Node or Server

# Demo system

## Nodes

- ESP32-S3
- Battery Backup
- DHT-11 Temperature Sensor
- MQ-2 Gas Sensor
- Camera + Yolo11n - Headcount

## Server

- STM32 + Wifi Router
- Receive and process data from Nodes
- Send dashboard and results to Emergency Response Personnel

# Product concept

## Nodes

- Cheaper MCU
- Battery Backup
- Certified Smoke and Temperature sensors
- Reliable Headcount - eg. advanced mmWave Radars

## Server

- Meshed system
- Battery backup
- 1 Server / 5 Nodes
