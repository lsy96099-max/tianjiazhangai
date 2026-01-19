function u = controller2d_avoid(robot_pos, target_pos, p)
% 地面机器人避障控制器（栅格+Dijkstra）
% 输入:
%   robot_pos  [2x1]  世界坐标
%   target_pos [2x1]  世界坐标（动态）
%   p          参数结构体（含 p.env.occ_grid）
% 输出:
%   u          [2x1]  速度指令

    %% 基本参数
    grid = p.env.occ_grid;     % 1: free, 0: obstacle
    [H, W] = size(grid);
    res = p.env.grid_res;
    vmax = p.controller2d.vel;

    %% 世界坐标 → 栅格坐标
    rx = round(robot_pos(1)/res);
    ry = round(robot_pos(2)/res);
    tx = round(target_pos(1)/res);
    ty = round(target_pos(2)/res);

    rx = min(max(rx,1),W);
    ry = min(max(ry,1),H);
    tx = min(max(tx,1),W);
    ty = min(max(ty,1),H);

    %% 如果目标在障碍里：直接停
    if grid(ty,tx) ~= 1
        u = [0;0];
        return;
    end

    %% ---------- Dijkstra（目标为源） ----------
    dist = inf(H,W);
    visited = false(H,W);
    queue = zeros(H*W,3);
    qh = 1; qt = 1;

    dist(ty,tx) = 0;
    queue(qt,:) = [ty tx 0]; qt = qt + 1;

    dirs = [-1 0; 1 0; 0 -1; 0 1; ...
            -1 -1; -1 1; 1 -1; 1 1];
    costs = [1 1 1 1 sqrt(2) sqrt(2) sqrt(2) sqrt(2)];

    while qh < qt
        cur = queue(qh,:); qh = qh + 1;
        y = cur(1); x = cur(2);

        if visited(y,x)
            continue;
        end
        visited(y,x) = true;

        for k = 1:8
            ny = y + dirs(k,1);
            nx = x + dirs(k,2);

            if ny<1||ny>H||nx<1||nx>W
                continue;
            end
            if grid(ny,nx) ~= 1 || visited(ny,nx)
                continue;
            end

            nd = dist(y,x) + costs(k);
            if nd < dist(ny,nx)
                dist(ny,nx) = nd;
                queue(qt,:) = [ny nx nd];
                qt = qt + 1;
            end
        end
    end

    %% ---------- 机器人沿距离下降方向走 ----------
    best = [ry rx];
    best_dist = dist(ry,rx);

    for k = 1:8
        ny = ry + dirs(k,1);
        nx = rx + dirs(k,2);

        if ny<1||ny>H||nx<1||nx>W
            continue;
        end
        if grid(ny,nx) ~= 1
            continue;
        end

        if dist(ny,nx) < best_dist
            best = [ny nx];
            best_dist = dist(ny,nx);
        end
    end

    %% 栅格 → 世界坐标
    next_pos = ([best(2); best(1)] - 0.5) * res;
    dir = next_pos - robot_pos;

    if norm(dir) < 1e-3
        u = [0;0];
    else
        u = vmax * dir / norm(dir);
    end
end
