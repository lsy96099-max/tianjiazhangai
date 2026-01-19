function p = environ_constants(options)
% Holds user options and initializes data structures

    if ~isfield(options, 'env_size')
        options.env_size = 100;
    end
    if ~isfield(options, 'n_targets')
        options.n_targets = 30;
    end
    if ~isfield(options, 'n_robots_2d')
        options.n_robots_2d = 20;
    end
    if ~isfield(options, 'n_robots_3d')
        options.n_robots_3d = 10;
    end
    if ~isfield(options, 'seed')
        options.seed = prod(clock);
    end
    if ~isfield(options, 'v_max')
        options.v_max = 2;
    end
    if ~isfield(options, 'animate')
        options.animate = true;
    end
    if ~isfield(options, 'tMax')
        options.tMax = 1000;
    end
    if ~isfield(options, 'static')
        options.static = false;
    end
    if ~isfield(options, 'folder')
        options.folder = 'results';
    end
    if ~isfield(options, 'decentralized')
        options.decentralized = true;
    end
    if ~isfield(options, 'use_phd_2d')
        options.use_phd_2d = true;
    end
    if ~isfield(options, 'use_phd_3d')
        options.use_phd_3d = true;
    end

    s = RandStream('mt19937ar','Seed',int32(options.seed));
    RandStream.setGlobalStream(s);
    p.sim.seed = s;

% ================= SIMULATION OPTIONS =================
    p.sim.animate = options.animate;
    p.sim.movie = 0;
    p.sim.frame_rate = 15;
    p.sim.entropy_thresh = 0.1;
    p.sim.ospa_cutoff = 10;
    p.sim.folder = options.folder;
    p.sim.tMax = options.tMax;
    p.sim.decentralized = options.decentralized;

% ================= ENVIRONMENT OPTIONS =================
    if numel(options.env_size)==1
        options.env_size = options.env_size*[1 1];
    end

    p.env.bndry = bsxfun(@times,options.env_size,[0 0;1 0;1 1;0 1]);
    [x,y] = poly2cw(p.env.bndry(:,1),p.env.bndry(:,2));
    p.env.bndry = [x y];

    p.env.obst = {};
    p.env.polygons = {p.env.bndry};
    p.env.bbox = bounding_box(p.env.bndry);

    p.env.area = polyarea(p.env.bndry(:,1),p.env.bndry(:,2));
    p.env.nAccess = 1;
    p.env.access_points = [0;0];

    %% ===== ADD: 100x100 栅格地图 =====
    p.env.grid_size = [100 100];
    p.env.grid_res  = options.env_size(1)/100;
    p.env.occ_grid  = zeros(100,100);

    %% ===== ADD: 非凸障碍（示例）=====
    p.env.obst{end+1} = [30 30;55 30;55 40;45 40;45 55;30 55];
    p.env.obst{end+1} = [70 10;85 10;85 25;70 25];

    %% ===== ADD: polygon → 栅格 =====
    for ix = 1:100
        for iy = 1:100
            xw = (ix-0.5)*p.env.grid_res;
            yw = (iy-0.5)*p.env.grid_res;
            for k = 1:length(p.env.obst)
                if inpolygon(xw,yw,...
                        p.env.obst{k}(:,1),...
                        p.env.obst{k}(:,2))
                    p.env.occ_grid(iy,ix) = 1;
                end
            end
        end
    end

% ================= TARGET OPTIONS =================
    p.env.nTargets = options.n_targets;
    if options.static
        p.target.v_max = 0;
        p.target.w_max = 0;
    else
        p.target.v_max = options.v_max;
        p.target.w_max = 1;
    end
    p.env.rate = 10;

% ================= ROBOT OPTIONS =================
    p.env.nBots_2d = options.n_robots_2d;
    p.env.nBots_3d = options.n_robots_3d;

% ================= SENSOR 2D =================
    theta = linspace(0,2*pi,20);
    R = 5;
    fp = R*[cos(theta') sin(theta')];
    [x,y] = poly2cw(fp(:,1),fp(:,2));
    p.sensor2d.footprint = [x y];
    p.sensor2d.area = min(polyarea(x,y),p.env.area);
    p.sensor2d.radius = polydiam(p.sensor2d.footprint)/2;
    p.sensor2d.CovD = 0.25*(R/5)^2;
    p.sensor2d.Sigma = Inf;
    p.sensor2d.Pfn = 0.2;
    p.sensor2d.pk0 = 0.75;
    p.sensor2d.mu_c = -log(p.sensor2d.pk0);
    p.sensor2d.kappa = p.sensor2d.mu_c/p.sensor2d.area;
    p.sensor2d.rate = 2;

% ================= SENSOR 3D =================
    R = 1;
    fp = R*[cos(theta') sin(theta')];
    [x,y] = poly2cw(fp(:,1),fp(:,2));
    p.sensor3d.footprint = [x y];
    p.sensor3d.area = min(polyarea(x,y),p.env.area);
    p.sensor3d.radius = polydiam(p.sensor3d.footprint)/2;
    p.sensor3d.CovD = 0.25*(R/5)^2;
    p.sensor3d.Sigma = Inf;
    p.sensor3d.Pfn = 0.2*sqrt(R/5);
    p.sensor3d.pk0 = @(q) max(1-0.05*q,0.01);
    p.sensor3d.mu_c = @(q) -log(max(1-0.05*q,0.01));
    p.sensor3d.kappa = @(q) -log(max(1-0.05*q,0.01))/(pi*q^2);
    p.sensor3d.rate = p.sensor2d.rate;

% ================= PHD FILTER OPTIONS =================
    p.phd.grid_size = 1;
    p.env.size = ceil([(p.env.bbox(4)-p.env.bbox(2))/p.phd.grid_size,...
                       (p.env.bbox(3)-p.env.bbox(1))/p.phd.grid_size]);

    p.phd.lambda = 1;
    if options.static
        p.phd.ps0 = 1; p.phd.ps1 = 1; p.phd.ps_d = 0;
    else
        p.phd.ps0 = 0.5; p.phd.ps1 = 0.999999; p.phd.ps_d = 2;
    end

    p.phd.mu_c = p.sensor2d.mu_c;
    p.phd.kappa = p.phd.mu_c/p.sensor2d.area;

    if options.static
        p.phd.mu_b = 0;
    else
        p.phd.mu_b = 0.05;
    end
    p.phd.birth_d = 5;

    area = p.env.area - ...
        max(options.env_size(1)-2*p.phd.birth_d,0)* ...
        max(options.env_size(2)-2*p.phd.birth_d,0);

    p.phd.gamma = p.phd.mu_b/area;

% ================= CONTROLLERS =================
    p.controller2d.vel = 2;
    p.controller2d.rate = 1;
    p.controller2d.use_phd = options.use_phd_2d;

    p.controller3d.vel = 10;
    p.controller3d.rate = p.controller2d.rate;
    p.controller3d.elevation_min = 2;
    p.controller3d.elevation_max = 20;
    p.controller3d.w_cell = 3;
    p.controller3d.use_phd = options.use_phd_3d;

% ================= COMM =================
    p.comm.Rc_robot = Inf;
    p.comm.Rc_server = Inf;

% ================= SIM PARAMS =================
    p.sim.date = now;
    p.sim.linewidth = 2;
    p.sim.fs = 14;
    p.sim.phd_grid_size = p.phd.grid_size;
    p.sim.plot_window = 50;
    p.sim.p_top = 0.04;
    p.sim.p_right = 0.02;
    p.sim.t_window = 50;

end
