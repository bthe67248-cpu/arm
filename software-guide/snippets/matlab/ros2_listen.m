%% ros2_listen.m - watch the arm's joint states from MATLAB (ROS Toolbox)
% MATLAB must see the same ROS_DOMAIN_ID and network as your ROS 2 machine.
node = ros2node("/matlab_listener");
sub = ros2subscriber(node, "/joint_states", "sensor_msgs/JointState");
msg = receive(sub, 5);            % wait up to 5 s for one message
disp(msg.name')
disp(rad2deg(msg.position'))
