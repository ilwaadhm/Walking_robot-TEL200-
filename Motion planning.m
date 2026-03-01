function part_1(varargin) 

    opt.niterations = 500;
    opt.movie = [];
    opt = tb_optparse(opt, varargin);
    L1 = 0.1; L2 = 0.1;
    forward_step = 0.002;  % Forward movement distance per iteration


    fprintf('create leg model\n');

%% create the leg links based on DH parameters
%                    theta   d     a  alpha  
links(1) = Link([    0       0    0   pi/2 ], 'standard');
links(2) = Link([    0       0    L1   0   ], 'standard');
links(3) = Link([    0       0   -L2   0   ], 'standard');

% now create a robot to represent a single leg
leg = SerialLink(links, 'name', 'leg', 'offset', [pi/2   0  -pi/2]);

% define the key parameters of the gait trajectory
xf = 5;
xb = -xf;   % forward and backward limits for foot on ground
y = 5;              % distance of foot from body along y-axis
zu = 2; 
zd = 5; 
segments = [xf y zd; xb y zd; xb y zu; xf y zu] * 0.01;

% Generate a cyclic trajectory with smooth acceleration and deceleration
cycle_points = segments;  % Use only 4 points, not 8

%% Time vectors for each segment
times = [3, 0.5, 1, 0.5];
dt = 0.01;
n_steps = sum(times) / dt;
a = times(1) + times(2);
b = times(1) + times(2) + times(3);
t1 = linspace(0, times(1), n_steps * (times(1) / sum(times)));
t2 = linspace(0, times(2), n_steps * (times(2) / sum(times)));
t3 = linspace(0, times(3), n_steps * (times(3) / sum(times)));
t4 = linspace(0, times(4), n_steps * (times(4) / sum(times)));

% Combine time vectors
t = [t1, t2 + times(1), t3 + a, t4 + b];

% Interpolation for smooth trajectory
x_traj = interp1([0, times(1), a, b], cycle_points(:, 1), t, 'pchip');
y_traj = interp1([0, times(1), a, b], cycle_points(:, 2), t, 'pchip');
z_traj = interp1([0, times(1), a, b], cycle_points(:, 3), t, 'pchip');

fprintf('create trajectory\n');

segments = [segments; segments];
tseg = [3 0.25 0.5 0.25]';
tseg =  [tseg; tseg];
x = mstraj(segments, [], tseg, segments(1,:), 0.01, 0.1);

% pull out the cyclebas
fprintf('inverse kinematics (this will take a while)...');
xcycle = x(100:500,:);
qcycle = leg.ikine( transl(xcycle), 'mask', [1 1 1 0 0 0] );

% dimensions of the robot's rectangular body, width and height, the legs
% are at each corner.
W = 0.1; L = 0.2;

%% Plot the smooth cyclic trajectory
figure;
plot3(x_traj, y_traj, z_traj, 'LineWidth', 2);
grid on;
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Smooth Cyclic Trajectory of Walking Robot Leg');
fprintf('\nanimate\n');
plotopt = {'noraise', 'noname','nobase', 'noshadow', 'nowrist', 'nojaxes', 'delay', 0};

%% create 4 leg robots.  Each is a clone of the leg robot we built above,

legs(1) = SerialLink(leg, 'name', 'leg1');
legs(2) = SerialLink(leg, 'name', 'leg2', 'base', transl(-L, 0, 0));
legs(3) = SerialLink(leg, 'name', 'leg3', 'base', transl(-L, -W, 0)*trotz(pi));
legs(4) = SerialLink(leg, 'name', 'leg4', 'base', transl(0, -W, 0)*trotz(pi));

%% create a fixed size axis for the robot, and set z positive downward
clf;
axis([-1 1 -1 1 -0.15 0.5]);
axis equal
set(gca, 'Zdir', 'reverse');     % Z into the screen
set(gca, 'Xdir', 'normal');      % X to the right
set(gca, 'Ydir', 'normal');      % Y upward
set(gca, 'Projection', 'orthographic');  
grid on
hold on

%% draw the robot's body
body_patch = patch([0 -L -L 0], [0 0 -W -W], [0 0 0 0], ...
    'FaceColor', 'r', 'FaceAlpha', 0.5);
% instantiate each robot in the axes
% instantiate each robot just once
% instantiate each robot in the axes
for i=1:4
    legs(i).plot(qcycle(1,:), plotopt{:});
end

hold off


%% Define the forward movement distance and rotation 
target_distance = 100;   % cm
turn_angle = 10;  % degrees

% Path sequence (move forward by 10 cm and then rotate by 1 degree)
path_sequence = {
    struct('type', 'move', 'value', target_distance ),...
    struct('type', 'turn', 'value', turn_angle), ...
    pause(1); 
};
k = 1;
pose = eye(4);  
video_filename = 'part_1.mp4';
v = VideoWriter(video_filename, 'MPEG-4');
v.FrameRate = 5;
open(v);
%%  calling user-defined move_forward and rotate functions
move_forward(legs, opt, body_patch, forward_step, L, W, qcycle, path_sequence, v); 
rotate(pose, path_sequence, legs, body_patch, L, W, qcycle, k, opt, v);

close(v);
disp(['Video saved to ', video_filename]);



end