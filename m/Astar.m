%***************************************
%Author: ouClassmate   ——2025.8.19
%Filename: Astar.m
%***************************************

function [path, open_set, close_set] = Astar(map, start, goal)
    % map为二值（0和1）矩阵，start和goal均为坐标，分别对应其在矩阵中的行和列
    if nargin < 3
        error('输入参数不足，请提供地图、起点和终点信息');
    end
    checkInput(map, start, goal);  % 检查输入
    start = int32(start);
    goal = int32(goal);
    [map_height, map_width] = size(map);
    start_node = coordinate2node(start, 0, Mdistance(start, goal));     % 起点结点化
    open_set = [start_node];
    close_set = [];
    bias_list = {[-1 -1], [-1 0], [-1 1], [0 -1], [0 1], [1 -1], [1 0], [1 1]};    % 结点周围8个结点的坐标增量
    while(1)
         [~, min_cost_node_idx] = min(open_set(:, 7));
         current_parent_node = open_set(min_cost_node_idx, :);
%          disp(current_parent_node(:, 1:2));
%          disp(goal);
         if all(current_parent_node(:, 1:2) == goal)
             goal_node = current_parent_node;
             break;
         end
         open_set(min_cost_node_idx, :) = [];
         close_set = [close_set; current_parent_node];
         for bias_i = 1:length(bias_list)
             bias = int32(bias_list{bias_i});
%              disp(class(current_parent_node(1:2, :)));
%              disp(class(bias));
             neighbor = current_parent_node(1:2) + bias;  % 邻结点
             if any(neighbor < 1) || neighbor(1) > map_height || neighbor(1) > map_width
                 % Neighbor is outside the map, skip
                 continue;
             elseif map(neighbor(1), neighbor(2)) == 1
                 % Neighbor is inside an obstacle, skip
                 continue;
             elseif find_node(close_set, neighbor)
                 % Neighbor is inside the close_set, skip
                 continue;
             else
                 % 邻结点为自由结点
                 if all(bias ~= 0)  
                       neighbor_cost = 14;  % 相邻结点在对角线位置
                 else
                        neighbor_cost = 10;    % 相邻结点有一边重合
                 end
                 G_cost_neighbor = current_parent_node(5) + neighbor_cost;
                 H_cost_neighbor = Mdistance(neighbor, goal);
                 % F_cost_neighbor = G_cost_neighbor + H_cost_neighbor;
                 idx = find_node(open_set, neighbor);
                 if idx  % 邻结点在open_set中
                     if G_cost_neighbor < open_set(idx, 5)
                         open_set(idx, 3:4) = current_parent_node(1:2);   % 更改邻结点的父结点
                         % 更新G值、F值
                         open_set(idx, 5) = G_cost_neighbor;      
                         open_set(idx, 7) = G_cost_neighbor + open_set(idx, 6);
                     end
                 else
                     % 将邻结点放入open_set中
                     open_set = [open_set; coordinate2node(neighbor, G_cost_neighbor, H_cost_neighbor, current_parent_node)]; 
                 end
             end    
         end
%          open_set(open_set == current_parent_node) = [];
%          close_set = [close_set, current_parent_node];
    end
    
    path = [goal];
    back_node = goal_node;
    [close_set_heigh, ~] = size(close_set);
    for i = 1:close_set_heigh
        parent_idx = find_node(close_set, back_node(3:4));
        path = [close_set(parent_idx, 1:2); path];
        back_node = close_set(parent_idx, :);
        if all(close_set(parent_idx, :) == start_node)
            break;
        end
    end

end


function checkInput(map, q_start, q_goal)

    [mapHeight, mapWidth] = size(map);
    
    if mapWidth < 1 || mapHeight < 1
        error('地图尺寸有误，请检查是否输入了正确的二维地图。');
    end
    
    [x, y] = size(q_start);
    if x ~= 1 || y ~= 2
        error('点坐标应为1×2矩阵，如：[20, 30]。');
    elseif q_start(1) < 0 || q_start(1) > mapWidth || q_start(2) < 0 || q_start(2) > mapHeight
        error('点坐标不能超出地图范围。');
    end
    
    [x, y] = size(q_goal);
    if x ~= 1 || y ~= 2
        error('点坐标应为1×2矩阵，如：[20, 30]。');
    elseif q_goal(1) < 0 || q_goal(1) > mapWidth || q_goal(2) < 0 || q_goal(2) > mapHeight
        error('点坐标不能超出地图范围。');
    end
end

function node = coordinate2node(son_coor, G_cost, H_cost, parent_node) 
% 将坐标转换为结点结构，行向量表示，对应行列坐标、父结点行列坐标、G_cost、H_cost、F_cost
    if nargin < 4
        node = [son_coor(1) son_coor(2) son_coor(1) son_coor(2) G_cost H_cost G_cost + H_cost];
        return;
    end
    node = [son_coor(1) son_coor(2) parent_node(1) parent_node(2) G_cost H_cost G_cost + H_cost];
end

function idx=find_node(node_set, node_coor)
% 寻找某个结点在结点集合中的索引
    [set_height, ~] = size(node_set);
    for i = 1:set_height
        if all(node_set(i, 1:2) == node_coor)
            idx = i;
            return;
        end
    end
     idx = 0;
end


% 两节点之间曼哈顿距离
function [Md] = Mdistance(node_coor1, node_coor2)
    node_coor1_2 = node_coor1 - node_coor2;
    Md = abs(node_coor1_2(1)) + abs(node_coor1_2(2));
    Md = Md * 10; 
    Md = int32(Md);
end











