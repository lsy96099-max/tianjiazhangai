function h = main(options)
% This is the master function for the simulation
options.n_robots_3d = 18; options.n_robots_2d = 6; options.n_targets = 20; options.env_size = [100 100]; options.seed = 0; options.v_max = 2; options.animate = true; options.tMax = 300; options.mu_b = 0;
options = struct();
options.n_robots_3d = 10;  % One 3D UAV for training
options.n_robots_2d = 3;  % One 2D robot
options.n_targets = 10;   % Number of targets
options.env_size = [100 100];  % Environment size
options.seed = 0;         % Random seed for reproducibility
options.v_max = 2;        % Maximum velocity
options.animate = true;  % No animation during training
options.tMax = 100;       % Max
options.mu_b = 0;       % Sma
set_path();
% close all;

% Initialize constants and data structures
h.params = environ_constants(options);
if h.params.sim.movie
    h.params.sim.animate = 1;
end


bbox = h.params.env.bbox; % bounding box of env
width = bbox(3) - bbox(1);
height = bbox(4) - bbox(2);
factor = 0.1; % factor to grow the bounding box to place targets outside of env

h.server = init_server(h);% for centralized filter for comparison

% 3d robots. Pose is [x y z]
z0 = h.params.controller3d.elevation_min;
q0 = bsxfun(@plus, bbox(1:2)' + [0.4*width; 0], bsxfun(@times, [0.2*width; 0.1*height], rand(2, h.params.env.nBots_3d)));
q0 = [q0; z0*ones(1, h.params.env.nBots_3d)];

% 2d robots. Pose is [x y 0]
z1 = 0;
q1 = bsxfun(@plus, bbox(1:2)' + [0.4*width; 0], bsxfun(@times, [0.2*width; 0.1*height], rand(2, h.params.env.nBots_2d)));
q1 = [q1; z1*ones(1, h.params.env.nBots_2d)];

[V, C] = VoronoiBounded([q0, q1]', h.params.env.bndry);

% Initialize robots
for i = 1:h.params.env.nBots_3d
    h.robots(i) = init_robot(h, q0(:,i), V(C{i},:), i, true);
end

for i = 1:h.params.env.nBots_2d
    h.robots(i+h.params.env.nBots_3d) = init_robot(h, q1(:,i), V(C{i+h.params.env.nBots_3d},:), i, false);
end

%Initial voronoi cells for 2d&3d all together
%q = [q0, q1];
%[V, C] = VoronoiBounded(q', h.params.env.bndry);
%h.robots = [h.robots_3d, h.robots_2d];
%for i = 1:(h.params.env.nBots_2d + h.params.env.nBots_3d)
%    h.robots(i) = init_robot(h, q(:,i), V(C{i},:), i);
%end

% Initialize targets
t0 = bsxfun(@plus, bbox(1:2)' - factor*[width; height], ...
    bsxfun(@times, (1+2*factor)*[width; height], rand(2, h.params.env.nTargets)));
t0 = [t0; 2*pi*rand(1, h.params.env.nTargets)]; % add orientation

for i = 1:h.params.env.nTargets
    h.targets(i) = init_target(h, t0(:,i), i);
end

% Initialize animation window, if desired
if h.params.sim.animate > 0
    h = init_animation(h);
end

% Run the simulation
try
    parpool;
catch

end

 h = run_simulation(h);

% Save data
if h.params.sim.movie == 1
    close(h.viz.aviobj);
end
if ~exist(h.params.sim.folder, 'dir')
    mkdir(h.params.sim.folder)
end

% Remove extraneous data
if h.params.sim.animate == 1
    h = rmfield(h, 'viz');
end

% h = rmfield(h, 'temp');

% scenario = h.params.env.scenario;
% h.params = rmfield(h.params, 'env');
% h.params.env.scenario = scenario;

names = fieldnames(h.robots);
names = names(~strcmp(names, 'data'));
h.robots = rmfield(h.robots, names);

names = fieldnames(h.server);
names = names(~strcmp(names, 'data'));
h.server = rmfield(h.server, names);

%save(sprintf('/%s/Results%s.mat', h.params.sim.folder, datestr(h.params.sim.date,'yymmdd_HHMMSS')),'h')
