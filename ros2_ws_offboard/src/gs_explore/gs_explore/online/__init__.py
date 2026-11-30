"""Online planning: the session logic and the transports it talks through.

The session never touches ROS or the network directly. A Transport delivers new
keyframes and the robot pose each cycle and takes the decision back. ReplayTransport
(recorded run packages) exists now; the rover <-> NRP bridge will be another Transport.
"""
