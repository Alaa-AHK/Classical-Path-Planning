# 🏎️ Path Planning for Autonomous Racing Car

This project implements a simple **classical path planning algorithm** for an autonomous racing car.  
It takes the car’s current position (`CarPose`) and a set of cones (yellow and blue) as input, and generates a list of points (`Path2D`) representing a safe path for the car to follow.

## 🚀 Key Features
- Stepwise movement starting from the car’s current yaw direction  
- handles yellow and blue cones individually for safe navigation  
- Moves toward the midpoint between both cones when available  
- Curved path generation using spline interpolation  
- Fallback straight path when no cones are detected  

## ⚠️ Limitations
The path may go off-lane or become unsmooth in sharp turns due to cone pairing and yaw initialization limitations.
