![Custom-Nocturna-Project-Logo](additional_documentation_NF/imgs/NocturnaPNG.png)

# Nocturna

Nocturna is the cutting edge of intelligent robotics platform development programmed to monitor against diurnal bias.
By deploying an autonomous fleet of Nox in areas traditionally challenging to monitor nocturnal activities or behavior changes, we are able to provide enhanced introspection that traditional methods struggle to provide.

## Preview

<!--  Preview section with images and captions-->

## Features

### Robot Platform

- __Unitree Go2 EDU XT-16__ Quadruped legged locomotion platform with hardware and control interface.
- <!-- continue list-->

### Sensor Suite

- <!-- continue list-->
  
### Perception

- <!-- continue list-->

### Navigation & Mapping

- <!-- continue list-->

### System Management & Monitoring

- <!-- continue list-->

### Network & UX

- <!-- continue list-->

## General Structure

```text
nox/                                             
├── nox_ws/                         # Software Workspace
|   └── src/                        
|       ├── nox_bringup/            # System launch
|       ├── nox_description/        # Visiual & Models 
|       ├── nox_interfaces/         # Custom ROS 2 msgs, srvs, actions
|       ├── nox_localization/       # SLAM & Pose Estimation
|       ├── nox_navigation/         # Autonmous Nav & Obstacle Avoidance
|       ├── nox_state_machine/      # Node Lifecycle Management
|       ├── nox_perception/         # Stereovision Depth & AI
|       ├── go2_nox/                # Go2 packages
|       └── hesai_nox/              # Hesai XT-16 packages
├── hardware/                       # 3D CAD files
└── docs/                           # Additional Documentation
```

## Installation Instructions

- <!-- to be written-->

## Safety

- <!-- to be written-->

## Third-Party Notice

- <!-- to be written-->

## Contributor

[Nicolas Frey](https://github.com/MakerFrey)
