# Drone Competition Judging System

This is a judging system for drone competitions, designed to assess the performance of competing teams in drone recognition tasks. The system provides real-time video display, score calculation, and result validation functions.

## Features

- Real-time display of drone video streams
- Automated scoring system
- Real-time display of team information and scores

## Instructions

### Step 1: Connect Devices
Connect to the local network of the drone.

### Step 2: Run the Demo
```bash
chmod +x demo.sh
./demo.sh
```
After running the script, the interface will display information such as team names, answers, and images. Related settings can be modified in the teams.yaml file. Be sure to set the MASTER IP to the IP address of the team’s computer.

### Step 3: Scoring
- Takeoff and landing, window crossing, and sensor light tracking are manually scored.
- Ball recognition is automatically scored, and the judging system will only accept one recognition result.
- Please send the results after all recognition tasks are completed.

### Scoring Rules (Total 100 Points)
- Basic Maneuvers (Total 30 Points)
- Drone takeoff: 15 points
- Drone landing: 15 points

### Ball Recognition Task (Total 20 Points)
- Two balls, each worth 10 points.

### Window Crossing Task (Total 20 Points)
- Drone crosses through the circle marked as the fire point: 20 points.

### Sensor Light Tracking Task (Total 30 Points)
Three sensor lights will light up sequentially. The drone needs to reach each one and turn it off in order.
- Each sensor light: 10 points.

In case of a tie, the team with the shorter time wins.

## System Requirements
- ROS environment
- Python 3
- PyQt5
- OpenCV

## License
[License Type]

## Language
[简体中文](README_CN.md) | English