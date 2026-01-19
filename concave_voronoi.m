function [regions, label_map] = concave_voronoi(map, poses)
    % 输入: 
    %   map - 三值矩阵 (0:空闲, 1:障碍, 0.5:未知)
    %   poses - N×2矩阵，每行[行,列]表示机器人位置
    %
    % 输出: 
    %   regions - 1×N的cell数组，每个cell包含某区域的所有栅格坐标[行,列]
    %   label_map - 存储归属的机器人索引
    
    % 初始化变量
    [rows, cols] = size(map);
    label_map = zeros(rows, cols);      % 归属标签矩阵
    dist_map = inf(rows, cols);         % 距离矩阵
    visited = false(rows, cols);       % 访问标记
    
    % 定义8邻域方向（行偏移, 列偏移, 移动代价）
    directions = [-1, 0, 1;     % 上
                  1, 0, 1;      % 下
                  0, -1, 1;     % 左
                  0, 1, 1;      % 右
                  -1, -1, sqrt(2);  % 左上
                  -1, 1, sqrt(2);   % 右上
                  1, -1, sqrt(2);   % 左下
                  1, 1, sqrt(2)];   % 右下
    
    % 初始化优先队列（存储[行, 列, 距离, 机器人ID]）
    queue = [];
    
    % 将机器人位置加入队列
    for i = 1:size(poses, 1)
        r = poses(i, 2);
        c = poses(i, 1);
        dist_map(r, c) = 0;
        label_map(r, c) = i;
        queue = [queue; r, c, 0, i];
    end
    
    % Dijkstra算法核心
    while ~isempty(queue)
        % 按距离排序队列（最小距离优先）
        [~, idx] = min(queue(:, 3));
        current = queue(idx, :);
        queue(idx, :) = [];
        
        r = current(1); c = current(2); 
        dist = current(3); robot_id = current(4);
        
        % 跳过已处理节点
        if visited(r, c)
            continue;
        end
        visited(r, c) = true;
        
        % 遍历8邻域
        for k = 1:size(directions, 1)
            nr = r + directions(k, 1);
            nc = c + directions(k, 2);
            
            % 边界检查
            if nr < 1 || nr > rows || nc < 1 || nc > cols
                continue;
            end
            
            % 跳过障碍物/未知区域或已访问区域
            if map(nr, nc) ~= 0 || visited(nr, nc)
                continue;
            end
            
            % 计算新距离
            new_dist = dist + directions(k, 3);
            
            % 发现更短路径时更新
            if new_dist < dist_map(nr, nc)
                dist_map(nr, nc) = new_dist;
                label_map(nr, nc) = robot_id;
                queue = [queue; nr, nc, new_dist, robot_id];
            end
        end
    end
    
    % 构建区域输出
    regions = cell(1, size(poses, 1));
    for i = 1:size(poses, 1)
        [r_idx, c_idx] = find(label_map == i);
        regions{i} = [r_idx, c_idx];
    end
end