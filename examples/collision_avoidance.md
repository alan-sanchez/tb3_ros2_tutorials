## Example 3

The aim of example 3 is to combine the two previous examples and have the Turtlebot utilize its laser scan data to avoid collision with objects as it drives forward.

Begin by running the following commands in a new terminal.

### Run the Demo

Open a terminal and ssh into the Turtlebot

```bash
# Terminal 1 
ssh ubuntu@{IP_ADDRESS_OF_RASPBERRY_PI}
```

Within that same terminal, launch the TurtleBot3 robot bringup. Make sure to use the correct `TURTLEBOT3_MODEL` parameter for your system, either `burger` or `waffle_pi`.

```bash
# Terminal 1
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

Then open a new terminal and run the scan filter node on your local machine.

```bash
# Terminal 2
export TURTLEBOT3_MODEL=burger
ros2 run tb3_ros2_tutorials scan_filter
```

In another terminal, run ....
```bash

```
To stop the node from sending twist messages, type **Ctrl** + **c** in the terminal running the avoider node.

<!-- <p align="center">
  <img height=600 src="images/avoider.gif"/>
</p> -->

### The Code

```python
#!/usr/bin/env python3


```

### The Code Explained

Now let's break the code down.


**Previous Example:** [Filter Laser Scans](example_2.md)
**Next Example:** [Give Stretch a Balloon](.md)