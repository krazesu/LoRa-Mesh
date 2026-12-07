# LoRa Mesh Sensor Network for Air Quality Monitoring in Jeepneys

## Tech Stack

![Arduino](https://img.shields.io/badge/Arduino-IDE-00979D?logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![ESP8266](https://img.shields.io/badge/ESP8266-NodeMCU-E7352C?logo=espressif&logoColor=white)
![LoRa](https://img.shields.io/badge/LoRa-SX1278-008080)
![AODV](https://img.shields.io/badge/Routing-AODV-blue)
![DTN](https://img.shields.io/badge/Networking-DTN-orange)
![ThingSpeak](https://img.shields.io/badge/ThingSpeak-IoT-0076A8?logo=thingspeak&logoColor=white)
![MATLAB](https://img.shields.io/badge/MATLAB-Analytics-0076A8?logo=mathworks&logoColor=white)

A LoRa-based mesh sensor network designed to monitor PM2.5 concentrations inside public utility vehicles (PUVs), specifically UP-Ikot jeepneys. The system uses multi-hop wireless communication, dynamic routing, and delay-tolerant data transmission to collect and transmit air quality measurements in mobile environments.

## Overview

Traditional air quality monitoring systems often rely on stationary monitoring stations or cellular-based communication, which can limit coverage and increase operational costs.

This project implements a **LoRa-based mesh network** consisting of four air quality sensor nodes and a gateway node. Using Ad hoc On-Demand Distance Vector (AODV) routing and Delay-Tolerant Networking (DTN) mechanisms, the system enables sensor nodes to forward data through neighboring nodes and temporarily store measurements during network disconnections.

Collected PM2.5 measurements are transmitted to the ThingSpeak IoT cloud platform, where they are processed and visualized alongside calculated Air Quality Index (AQI) and estimated PM2.5 exposure values.

## System Architecture

The system consists of three main components:

### 1. Sensor Nodes

- PMS7003 PM2.5 air quality sensor
- NodeMCU ESP8266 microcontroller
- SX1278 LoRa transceiver module
- 433 MHz antenna
- Rechargeable 18650 lithium-ion battery
- USB-C charging interface and 5V boost converter

### 2. Gateway Node

- NodeMCU ESP8266 microcontroller
- SX1278 LoRa transceiver module
- 433 MHz antenna
- Wi-Fi connectivity

The gateway receives sensor data from the mesh network and forwards measurements to ThingSpeak through its REST API.

### 3. Cloud Integration

- ThingSpeak for cloud storage and visualization
- MATLAB for AQI computation and PM2.5 exposure estimation

## Key Features

- **LoRa Mesh Networking:** Enables multi-hop communication between distributed sensor nodes.
- **AODV Routing:** Dynamically discovers and maintains routes to the gateway using hop count and Received Signal Strength Indicator (RSSI).
- **Delay-Tolerant Data Transmission:** Implements store-and-forward mechanisms to buffer and retransmit data during temporary disconnections.
- **Dynamic Route Recovery:** Uses Route Request (RREQ), Route Reply (RREP), and Route Error (RERR) packets to maintain network connectivity.
- **Cloud-Based Monitoring:** Uploads PM2.5 measurements to ThingSpeak for remote monitoring.
- **Air Quality Visualization:** Displays calculated AQI and estimated PM2.5 exposure through custom dashboard widgets.
- **Network Performance Monitoring:** Evaluates round-trip time, packet delivery ratio, and throughput.

## Communication Protocol

The network implements an AODV-based routing mechanism with additional packet types for network maintenance and performance monitoring.

| Packet Type | Description |
|---|---|
| RREQ | Discovers available routes to the gateway |
| RREP | Provides route information, including hop count and RSSI |
| RERR | Notifies child nodes when a parent connection is lost |
| ACK | Confirms successful packet reception |
| RUPD | Broadcasts updated parent node and hop count information |
| NETR | Periodically reports network performance metrics |

### Store-and-Forward Mechanism

When a sensor node cannot successfully transmit its data, it attempts retransmission. If communication remains unsuccessful after a 120-second timeout, the node initiates route discovery to reconnect to the network.

Buffered data can then be retransmitted once connectivity is restored.

## Technology Stack

| Technology | Purpose |
|---|---|
| C++ | Microcontroller programming |
| ESP8266 | Sensor and gateway node control |
| LoRa (SX1278) | Wireless communication |
| AODV | Dynamic mesh routing |
| DTN | Store-and-forward data transmission |
| PMS7003 | PM2.5 measurements |
| ThingSpeak | IoT cloud platform |
| REST API | Sensor data transmission |
| MATLAB | AQI and exposure calculations |

## Experimental Evaluation

The system was evaluated through laboratory simulations, sensor calibration, LoRa range testing, and actual deployment inside UP-Ikot jeepneys.

### Sensor Calibration

The four PM2.5 sensor nodes were co-located with UP CARE's Robust Optical Aerosol Monitor (ROAM) for 24 hours.

| Sensor Node | R² |
|---|---:|
| Node 1 | 0.9089 |
| Node 2 | 0.8897 |
| Node 3 | 0.8902 |
| Node 4 | 0.8914 |

These results demonstrate a strong positive correlation between the developed sensor nodes and the reference measurements.

### Laboratory Testing

The mesh network was evaluated under controlled conditions using star and mesh topologies.

All 100 transmitted data packets were successfully received in both configurations, achieving a 100% packet delivery ratio.

### Field Deployment

The system was deployed inside UP-Ikot jeepneys for a one-hour field test.

| Sensor Node | Average RTT | Packet Delivery Ratio |
|---|---:|---:|
| Node 1 | 274 ms | 54.34% |
| Node 2 | 148 ms | 84.24% |
| Node 3 | 128 ms | 100%* |
| Node 4 | 144 ms | 23.71% |

*Node 3 achieved 100% packet delivery prior to disconnection.*

The field results demonstrated that node mobility, varying distances, and temporary network disconnections affected communication reliability.

Despite these challenges, the network maintained stable throughput during deployment.

## Challenges and Limitations

- Reduced packet delivery due to changing distances between mobile sensor nodes.
- Signal obstruction caused by non-line-of-sight conditions.
- Temporary disconnections when jeepneys moved outside the effective communication range.
- Reduced network coverage when intermediate nodes became unavailable.

## Future Improvements

- Optimize sensor node placement and network coverage.
- Deploy stationary relay nodes to improve connectivity.
- Improve buffering and retransmission mechanisms for prolonged disconnections.
- Implement more advanced packet prioritization strategies.
- Expand the network to support additional sensor nodes and wider monitoring areas.

## Project Context

**Research:** LoRa Mesh Sensor Network for Air Quality and Exposure Data in Jeepneys

**Institution:** University of the Philippines Diliman

**Department:** Electrical and Electronics Engineering Institute
