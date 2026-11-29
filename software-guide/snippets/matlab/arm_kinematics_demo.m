%% arm_kinematics_demo.m - FK and IK for the example arm in MATLAB
% Needs Robotics System Toolbox. First turn the xacro into plain URDF (in WSL):
%   xacro arm.urdf.xacro hw:=mock > arm.urdf
robot = importrobot('arm.urdf', 'DataFormat', 'row');
showdetails(robot)                        % check the joint order here!
q0 = homeConfiguration(robot);            % all zeros (arm straight out)
figure; show(robot, q0); axis equal

%% Forward kinematics: where is the tool for these joint angles?
% order: base_yaw shoulder elbow wrist_pitch wrist_roll gripper (confirm with showdetails)
q = [0.2 1.0 -1.5 -0.5 0 0];
T = getTransform(robot, q, 'tool0');      % 4x4 pose of tool0 in the base frame
disp(T(1:3, 4)')                          % compare with arm_kinematics.py fk()

%% Inverse kinematics: tool 20 cm out, 5 cm left, 5 cm up, pointing straight down
ik = inverseKinematics('RigidBodyTree', robot);
% Ry(+90 deg) turns the tool's x axis (its pointing direction) to world -z.
target = trvec2tform([0.20 0.05 0.05]) * axang2tform([0 1 0 pi/2]);
weights = [1 1 1 1 1 1];                  % [orientation x3, position x3]
guess = [0 1.2 -1.8 -0.9 0 0];            % start bent: helps it pick elbow-up
[qSol, info] = ik('tool0', target, weights, guess);
disp(info.Status); disp(rad2deg(qSol))
figure; show(robot, qSol); axis equal

%% Position only (ignore orientation): set the orientation weights to zero
[qPos, infoPos] = ik('tool0', trvec2tform([0.25 0 0.15]), [0 0 0 1 1 1], guess);
disp(infoPos.PoseErrorNorm)
