"""Online planning: the session logic and the transports it talks through.

The session never touches ROS directly. A Transport delivers new keyframes and the robot
pose each cycle and takes the decision back: ReplayTransport (recorded run packages) or
RosTransport (gs_explore/ros/explorer_node.py, live on the Jetson).
"""
