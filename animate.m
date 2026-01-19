function h = animate(h, t)

nr = length(h.robots);

% open figure
figure(h.viz.fig);

% Plot Server Belief %%%%%%%%%%%%%%%%%%%%%%
window = 1;
axes(h.viz.axes(window))

% update Voronoi diagram
% q = [h.robots.q];
% [V, C] = VoronoiBounded(q', h.params.env.bndry);
% for i = 1:length(h.viz.handle(window).voronoi)
%     if isempty(C{i})
%         set(h.viz.handle(window).voronoi(i), 'XData', V(C{i},1), 'YData', V(C{i},2), 'Visible', 'on');
%     else
%         set(h.viz.handle(window).voronoi(i), 'Visible', 'off');
%     end
% end
% for j = i+i:size(vx,2)
%     h.viz.handle(window).voronoi(j) = plot(vx(:,j), vx(:,j), ...
%         'Color', get(h.viz.handle(window).voronoi(1), 'Color'), ...
%         'LineStyle', get(h.viz.handle(window).voronoi(1), 'LineStyle'));
% end

% update PHD grid
min_xy = min(h.params.env.bndry);
max_xy = max(h.params.env.bndry);
sz = ceil((max_xy - min_xy) / h.params.sim.phd_grid_size);
subs = ceil(bsxfun(@minus, h.server.state.x', min_xy) / h.params.sim.phd_grid_size);
phd_grid = accumarray(subs, h.server.state.w, sz).';
set(h.viz.handle(window).grid, 'CData', min(phd_grid, 0.1)/0.1);

% update target locations
q = [h.targets.q];
q = q(:, [h.targets.active]); % remove inactive targets
set(h.viz.handle(window).targets, 'XData', q(1,:), 'YData', q(2,:));

% plot robot locations
for n = 1:nr
    r = h.robots(n);
    set(h.viz.handle(window).robots(n), 'XData', r.q(1), 'YData', r.q(2));

%     path = r.controller.control_points(r.data.path{t}, :);
%     set(h.viz.handle(window).paths(n), 'XData', path(:,1), 'YData', path(:,2));
%     if r.temp.explore_mode
%         set(h.viz.handle(window).paths(n), 'Color', 'r');
%     elseif r.temp.checkin_mode
%         set(h.viz.handle(window).paths(n), 'Color', 'b');
%     else
%         set(h.viz.handle(window).paths(n), 'Color', 'g');
%     end

    set(h.viz.handle(window).voronoi(n), 'XData', r.voronoi(:,1), 'YData', r.voronoi(:,2));

    set(h.viz.handle(window).paths(n), 'XData', r.temp.goal(1), 'YData', r.temp.goal(2));

    if isfield(h.viz.handle(window), 'footprints') && ~isempty(h.viz.handle(window).footprints(n))
        if r.q(3) > 0
            footprint = r.q(3) * r.sensor.footprint;
            set(h.viz.handle(window).footprints(n), 'XData', r.q(1) + footprint(:,1),...
                'YData', r.q(2) + footprint(:,2));
        else
            footprint = r.sensor.footprint;
        set(h.viz.handle(window).footprints(n), 'XData', r.q(1) + footprint(:,1),...
            'YData', r.q(2) + footprint(:,2));
        end
    end
end

% Plot # of Targets %%%%%%%%%%%%%%%%%%%%%%
window = 2;
axes(h.viz.axes(window))

set(h.viz.handle(window).line, 'XData', 1:t, ...
    'YData', h.server.data.lambda(1:t));
set(h.viz.handle(window).true, 'XData', 1:t, ...
    'YData', h.server.data.lambda_true(1:t));
set(h.viz.handle(window).found, 'XData', 1:t, ...
    'YData', h.server.data.num_targets_found(1:t));
xlims = [max(0,t-h.params.sim.t_window), max(h.params.sim.t_window,t)];
xlim(xlims);
xticks = 20*ceil(xlims(1)/20) : 20 : 20*floor(xlims(2)/20);
set(h.viz.axes(window), 'XTick', xticks);
tlims = max(1,t-h.params.sim.t_window) : t;
ylims = [0, 1.1*max(max(h.server.data.lambda(tlims), max(h.server.data.lambda_true(tlims))))];
ylim(ylims);

% Plot OSPA Error %%%%%%%%%%%%%%%%%%%%%%
window = 3;
axes(h.viz.axes(window))

ospa = h.server.data.ospa(1:t);
set(h.viz.handle(window).line, 'XData', 1:t, ...
    'YData', ospa);
xlims = [max(0,t-h.params.sim.t_window), max(h.params.sim.t_window,t)];
xlim(xlims);
xticks = 20*ceil(xlims(1)/20) : 20 : 20*floor(xlims(2)/20);
set(h.viz.axes(window), 'XTick', xticks);
tlims = max(1,t-h.params.sim.t_window) : t;
ylims = [0, 1.1*max(ospa(tlims))];
ylim(ylims);

drawnow;

% Save to movie if desired %%%%%%%%%%%%%%%%%%%%%%
if h.params.sim.movie == 1
    currFrame = getframe(h.viz.fig);
    writeVideo(h.viz.aviobj, currFrame);
end
