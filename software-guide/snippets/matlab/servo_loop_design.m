%% servo_loop_design.m - model one joint and tune a PD loop (Control System Toolbox)
% Plant: torque -> angle for a joint with inertia J and viscous damping b.
J = 0.0018 + 0.0020;     % rotor (reflected) + link inertia about the joint, kg m^2 (example)
b = 0.05;                % N m s/rad (example)
s = tf('s');
P = 1 / (J*s^2 + b*s);

C = pidtune(P, 'PD', 30);    % aim for about 30 rad/s crossover
CL = feedback(C*P, 1);
figure; step(CL, 0.5); grid on
stepinfo(CL)                 % rise time, overshoot, settling

% The servo's own loop runs inside the servo, with almost no delay. But a loop you
% close from the PC through the bus (or through a camera) sees ~20 ms of delay:
CLd = feedback(C*P*exp(-0.020*s), 1);
figure; step(CLd, 0.5); grid on
margin(C*P*exp(-0.020*s))    % phase margin shrinks with delay: why fast loops matter
