# UAV Waypoint Navigation and Obstacle Avoidance Simulator

## Project Overview

This project is a Python-based 2D simulation of UAV waypoint navigation and obstacle avoidance. It demonstrates how a drone can calculate a safe route between predefined locations while avoiding obstacles in a grid-based environment.

## Technologies Used

- Python
- Matplotlib
- Heapq
- A* Pathfinding Algorithm

## Features

- Predefined drone starting position and destination waypoints.
- Grid-based flight environment.
- Obstacle representation and detection.
- A* algorithm for safe path calculation.
- Visualization of the calculated flight path.

## How It Works

1. Define the drone's starting position and destination waypoints.
2. Define obstacles within the simulation environment.
3. Use the A* algorithm to calculate a safe path.
4. Navigate through the predefined waypoints.
5. Visualize the calculated route using Matplotlib.

## Installation

Install the required library:

```bash
python -m pip install matplotlib
```

## Run the Project

```bash
python uav_simulator.py
```

## Project Type

Educational software simulation. This project does not involve physical UAV hardware or real-world flight control.
