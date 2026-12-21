# Vision Pursuit Rover

Vision Pursuit Rover is an autonomous ROS 2 based rover that is designed to detect and follow a coloured target using its camera while avoiding obstacles in its path.
It is implemented using a Finite State Machine consisting of 4 main states:

- Search: The rover deploys a search algorithm to locate the coloured target.
- Pursue: Once the target is detected, the rover moves towards it.
- Avoid: When an obstacle is detected, the rover avoids bumping into it.
- Stop: Once the colored target is close enough to the rover, it stops.

## How to run
Before we run, it is necessary that ROS 2 is installed and configured. Along with that the rover and the computer must be connected to the same network as the rover will be accessed through SSH.
In order to run the code, connect to the rover through SSH and run the ROS 2 node from the designated package.

## Team Members
- Soham Raje
- Shreya Mahajan
- Pranjal Prasad

Demo videos (turtlesim and Rviz): [Google Drive](https://drive.google.com/drive/folders/1dq6ndbAeiTWgu_Y-5ZS8zj63heBWzbGq?usp=sharing)
