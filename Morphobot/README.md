# <h1 align="center">MORPHOBOT</h1>

<h3 align="center">Hybrid Ground–Aerial Transforming Robotic Platform</h3>

Morphobot is a hybrid robotic platform designed to integrate ground mobility and aerial flight into a single system. It combines a wheeled rover and a quadrotor through a servo-actuated morphing mechanism that reconfigures the robotic structure between ground and aerial configurations.

The platform incorporates four integrated wheel–propeller assemblies, allowing the same components to serve as wheels during ground locomotion and as propulsion units during flight. A mechanical transformation mechanism positions the arms between the two configurations, enabling the robot to transition between terrestrial and aerial modes.

The project focuses on mechanical design, structural analysis, actuation, propulsion integration, and system-level development of a transforming robotic platform.

<h2 align="center">TABLE OF CONTENTS</h2>

1. [Ground Mode](#1-ground-mode)
2. [Aerial Mode](#2-aerial-mode)
3. [Exploded View & Component Identification](#3-exploded-view--component-identification)
4. [Morphing Mechanism](#4-morphing-mechanism)
5. [Mechanical Design & CAD Architecture](#5-mechanical-design--cad-architecture)
6. [Engineering & Design Highlights](#6-engineering--design-highlights)
   - [6.1 Structural Design](#61-structural-design)
   - [6.2 Morphing Mechanism Design](#62-morphing-mechanism-design)
   - [6.3 Wheel–Propeller Integration](#63-wheelpropeller-integration)
   - [6.4 Aerodynamic Design](#64-aerodynamic-design)
   - [6.5 Finite Element Analysis](#65-finite-element-analysis)
   - [6.6 Mechanical Integration](#66-mechanical-integration)
   - [6.7 Design for Assembly](#67-design-for-assembly)
7. [Actuation & Electronics](#7-actuation--electronics)
   - [7.1 Servo Actuation](#71-servo-actuation)
   - [7.2 Motor Configuration](#72-motor-configuration)
   - [7.3 Electronic Speed Controllers](#73-electronic-speed-controllers)
   - [7.4 Flight Controller](#74-flight-controller)
   - [7.5 Power Distribution](#75-power-distribution)
   - [7.6 Battery Configuration](#76-battery-configuration)
   - [7.7 Wiring & Connections](#77-wiring--connections)
   - [7.8 Control Architecture](#78-control-architecture)
   - [7.9 System Integration](#79-system-integration)
8. [Gear Design Parameters](#8-gear-design-parameters)

<h2 align="center">1. GROUND MODE</h2>

The ground configuration enables Morphobot to operate as a four-wheeled rover. In this configuration, the four wheel–propeller assemblies are positioned to provide ground contact and mobility.

The wheel assemblies are integrated with the arm structures, creating a compact mechanical arrangement. The design incorporates a ducted wheel profile to provide ground contact while accommodating the propulsion system required for aerial operation.

<p align="center">
  <img src="Morphobot/IMAGES/ROVER.jpg" width="65%" alt="Morphobot Ground Configuration">
</p>

<p align="center"><em>Ground Configuration</em></p>

**Ground Mobility Demonstration**

<p align="center">
  <img src="Morphobot/ROVER_MOVE.gif" width="65%" alt="Morphobot Ground Movement">
</p>

<h2 align="center">2. AERIAL MODE</h2>

In the aerial configuration, the four arms extend outward to establish a quadrotor arrangement. Each arm carries a high-speed BLDC motor and propeller assembly, providing the thrust required for flight.

The transformation mechanism repositions the arms from their ground configuration to the flight configuration while maintaining the integrated wheel–propeller architecture.

<p align="center">
  <img src="Morphobot/IMAGES/DRONE.jpg" width="65%" alt="Morphobot Aerial Configuration">
</p>

<p align="center"><em>Aerial Configuration</em></p>

**Flight Demonstration**

<p align="center">
  <img src="Morphobot/FLIGHT.gif" width="65%" alt="Morphobot Flight Demonstration">
</p>

<h2 align="center">3. EXPLODED VIEW & COMPONENTs</h2>

The exploded assembly illustrates the major mechanical components and their arrangement within the Morphobot architecture. The assembly is organised around a central body, four morphing arms, wheel–propeller units, actuation components, and associated mounting elements.

<p align="center">
  <img src="Morphobot/IMAGES/morphobot_labelled_v2.png" width="85%" alt="Morphobot Labelled Exploded View">
</p>

<p align="center"><em>Exploded View and Component Identification</em></p>

The major subsystems include:

- **Central Body:** Houses the main structural elements, electronics, and mounting interfaces.
- **Morphing Arms:** Connect the central body to the wheel–propeller assemblies and provide the structural support required in both configurations.
- **Wheel–Propeller Assemblies:** Integrate the ground locomotion and aerial propulsion components.
- **Servo Actuation System:** Provides the torque required to reposition the arms during transformation.
- **Motor Mounts:** Provide the mounting interface for the BLDC propulsion motors.
- **Landing Gear:** Provides ground clearance and support during landing and take-off.
- **Electronic Components:** Include the flight controller, ESCs, power distribution, and associated wiring.

<h2 align="center">4. MORPHING MECHANISM</h2>

The morphing mechanism enables the transition between rover and quadrotor configurations through servo-actuated arm movement.

The arms are connected to the central body through rotational interfaces. Servo actuation drives the transformation, positioning the arms according to the required operating configuration.

Mechanical barriers are incorporated into the central body to define the terminal positions of the arms. These barriers provide contact surfaces for the arm structures and help maintain the intended configuration during operation.

<p align="center">
  <img src="Morphobot/MORPHING.gif" width="75%" alt="Morphobot Morphing Mechanism">
</p>

<p align="center"><em>Ground-to-Aerial Morphing Mechanism</em></p>

The mechanism is designed around the following considerations:

- Controlled arm rotation between ground and aerial configurations.
- Defined mechanical end positions using morph-up and morph-down barriers.
- Adequate clearance between moving components.
- Structural support at the arm-to-body interfaces.
- Minimisation of unwanted arm rotation under propulsion loads.

<h2 align="center">5. MECHANICAL DESIGN & CAD ARCHITECTURE</h2>

The mechanical architecture was developed using a modular CAD approach. Individual components were designed and assembled to evaluate the geometry, clearances, interfaces, and motion of the complete system.

The design incorporates a central body, four morphing arms, wheel–propeller assemblies, servo mounting interfaces, and landing gear.

The arm geometry is designed to accommodate the servo, motor mounting arrangement, and wheel rotation interface. The central body provides the mounting points for the arms and incorporates structural features for mechanical stops, electronics mounting, and weight optimisation.

The overall CAD assembly was evaluated in both ground and aerial configurations to examine component positioning and transformation compatibility.

**CAD Sketches**

<p align="center"><strong>FRONT VIEW</strong></p>

<p align="center">
  <img src="Morphobot/IMAGES/SKETCH_FRONT.png" width="65%" alt="Morphobot Front View Engineering Sketch">
</p>

<p align="center"><strong>SIDE VIEW</strong></p>

<p align="center">
  <img src="Morphobot/IMAGES/SKETCH_SIDE.png" width="65%" alt="Morphobot Side View Engineering Sketch">
</p>

<p align="center"><strong>TOP VIEW</strong></p>

<p align="center">
  <img src="Morphobot/IMAGES/SKETCH_TOP.png" width="65%" alt="Morphobot Top View Engineering Sketch">
</p>

<h2 align="center">6. ENGINEERING & DESIGN HIGHLIGHTS</h2>

### 6.1 Structural Design

The central body and arm structures form the primary load-bearing framework of Morphobot. The mechanical arrangement is designed to withstand the loads generated during ground locomotion, transformation, and aerial operation.

The arm geometry incorporates an L-shaped structural arrangement. This configuration helps reduce the horizontal offset between the applied propulsion load and the supporting structure, thereby limiting the moment that could cause unwanted arm rotation.

The central body incorporates mounting interfaces, structural supports, and mechanical barriers to maintain the required assembly geometry.

### 6.2 Morphing Mechanism Design

The morphing mechanism uses servo-driven rotational movement to transition the arms between the two operating configurations.

The central body incorporates dedicated morph-up and morph-down barriers. These features provide mechanical contact points that define the terminal arm positions and help transfer loads through the structure.

The arm geometry and barrier locations are designed to maintain the required configuration while avoiding interference during transformation.

### 6.3 Wheel–Propeller Integration
<p align="center">
  <img src="Morphobot/IMAGES/morphobot_exploded_labelled.png" width="65%" alt="Exploded arm view">
</p>

A key feature of Morphobot is the integration of ground wheels and aerial propulsion units within the same assembly.

The wheel rotates around a cylindrical extrusion provided on the arm structure. The BLDC motor is mounted beneath the arm, with sufficient clearance provided between the motor and the wheel interface to accommodate propeller rotation.

A small offset of 0.7 mm is incorporated between the main arm extrusion and the wheel's cylindrical extrusion to maintain the intended alignment between the wheel and propeller axes.

A retaining cap is fastened to the stationary arm extrusion to prevent unwanted wheel displacement and maintain the wheel's position during operation.

### 6.4 Aerodynamic Design

The wheel–propeller assembly incorporates a ducted geometry with an outer diameter of 173 mm.

The duct profile is designed to accommodate both ground contact and aerial propulsion. The outer circumference includes a filleted end profile to provide smoother ground interaction while maintaining a streamlined geometry.

The wheel geometry also incorporates a non-slip outer extrusion positioned above the spur gear plane, providing a suitable contact surface during rover operation.

### 6.5 Finite Element Analysis

Finite Element Analysis (FEA) was performed to evaluate the structural response of the arm under the applied propulsion load.

A maximum thrust load of 2640 g was considered at the motor mounting region, corresponding to the centre of the arm extrusion where the motor is installed.

The structural constraint was applied at the morph-up barrier interface of the lower central body.

A separate moment evaluation considered the thrust force acting at a distance of 108 mm from the constrained region to the centre of the duct.

These analyses were used to examine the structural loading conditions at the arm and central-body interfaces and to guide the mechanical design.

### 6.6 Mechanical Integration

The mechanical assembly incorporates dedicated mounting and clearance features to accommodate the servos, motors, wheels, and electronic components.

The arm design includes a HerkuleX servo mounting seat and provisions for MG995 servo placement. The wheel interface is designed around the cylindrical arm extrusion, while the motor mounting region is positioned to maintain propeller clearance.

The central body also includes:

- Battery strap mounting holes.
- Landing gear mounting interfaces.
- Electronics mounting provisions.
- Wiring and ventilation openings.
- Structural spacers and support extrusions.
- Fillets and material-reduction features.

### 6.7 Design for Assembly

The components are arranged to facilitate assembly, maintenance, and access to the mechanical and electronic subsystems.

Clearances are provided at the rotating interfaces, and the assembly incorporates accessible mounting points for the servos, motors, and central-body components.

<h2 align="center">7. ACTUATION & ELECTRONICS</h2>

The electronic architecture combines servo actuation, BLDC propulsion, electronic speed controllers, power distribution, and a flight controller to support the ground, aerial, and transformation functions.

### 7.1 Servo Actuation

Servo motors are used to drive the morphing mechanism and reposition the arms between the ground and aerial configurations.

The design incorporates two servo configurations:

- **HerkuleX DRS-0201:** Used for the primary morphing mechanism, providing the torque required for arm movement.
- **MG995:** Used in the servo-actuated mechanism associated with the wheel/gear arrangement.

The servo mounting interfaces are incorporated into the arm and central-body CAD architecture.

### 7.2 Motor Configuration

Four BLDC motors are used for aerial propulsion, with one motor mounted on each arm.

The propulsion motor considered for the design is the EMAX ECO II 2807, with a 1300 KV rating, operating with a 6S battery configuration.

Each motor drives a propeller and is positioned beneath the arm structure to maintain the required clearance from the wheel assembly.

### 7.3 Electronic Speed Controllers

Electronic Speed Controllers (ESCs) regulate the speed of the BLDC motors by controlling the electrical power supplied to them.

Four ESCs are used to independently control the four propulsion motors. The ESC arrangement is integrated with the central power distribution and flight controller architecture.

### 7.4 Flight Controller

The Cube Orange flight controller is used as the primary flight-control unit.

It manages the flight-control functions and provides the control outputs required by the propulsion system. It also serves as the central interface for integrating the vehicle's flight electronics.

### 7.5 Power Distribution

The power distribution architecture supplies the propulsion motors, servos, flight controller, and associated electronics.

Separate voltage regulation is considered for the servo systems to provide their required operating voltages.

- An 8.5 V BEC supply is considered for the HerkuleX servo.
- A 5 V BEC supply is considered for the MG995 servo.

### 7.6 Battery Configuration

A 6S battery configuration is considered for the propulsion system. The battery is positioned within the central body to maintain a compact assembly and support the overall mass distribution.

Battery strap holes are incorporated into the central-body design to provide secure mounting.

### 7.7 Wiring & Connections

The wiring architecture connects the battery, ESCs, propulsion motors, flight controller, servo systems, and regulated power supplies.

Dedicated wiring provisions and openings are incorporated into the mechanical structure to accommodate cable routing and reduce interference with moving components.

### 7.8 Control Architecture

The control architecture is organised around the flight controller, which interfaces with the ESCs and propulsion motors.

The servo actuation system provides the mechanical transformation between ground and aerial configurations. The power distribution system supplies the required operating voltages to the different electronic subsystems.

### 7.9 System Integration

The electrical and mechanical systems are integrated within the central body and arm assemblies.

The overall architecture considers the placement of the flight controller, ESCs, battery, servo systems, and wiring to maintain accessibility and compatibility with the morphing mechanism.

**Circuit Diagram**

<p align="center">
  <img src="Morphobot/IMAGES/CIRCUIT.png" width="80%" alt="Morphobot Circuit Diagram">
</p>

<p align="center"><em>Electrical and Control Architecture</em></p>

<h2 align="center">8. GEAR DESIGN PARAMETERS</h2>

The gear arrangement is incorporated into the servo-driven wheel mechanism to transmit rotational motion from the servo to the wheel assembly.

The gear pair consists of a smaller pinion gear connected to the servo and a larger driven gear integrated with the wheel mechanism.

<p align="center">
  <img src="Morphobot/GEAR.gif" width="65%" alt="Morphobot Gear Mechanism">
</p>

<p align="center"><em>Gear Mechanism</em></p>

<p align="center"><strong>Gear Specifications</strong></p>

<div align="center">

| Parameter | Value |
|:---:|:---:|
| Driven Gear Teeth | 28 |
| Pinion Gear Teeth | 14 |
| Gear Ratio | 2:1 |
| Module | 2 mm |
| Pressure Angle | 20° |
| Input Servo Speed | 60 RPM |
| Output Servo Speed | 30RPM |

</div>

<h2 align="center">MORPHOBOT</h2>
<h3 align="center">One Platform. Two Modes. One Transforming System.</h3>

<h2 align="center">TEAM MEMBERS</h2>

| Team Member |
|:---:|
| [Shijin George](https://github.com/Shijingeo) |
| [Rajat Mahapatra](https://github.com/Rajat-Mahapatra) |
| [Devyani Landge](https://github.com/DevyaniLandge) |
