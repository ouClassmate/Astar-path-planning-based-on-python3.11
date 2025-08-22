%***************************************
%Author: Yiming OU   ——2025.08.19
%Filename: main_Dijkstra.m
%***************************************
clear;
clc;

% 初始化地图
pic = imread('map.png');  %读取图像
pic_gray = rgb2gray(pic);  % 彩色图片转化为灰度图片
thresh = 0.9;  % 根据实际需求取值
map = imbinarize(pic_gray, thresh); % thresh=0.5 表示将灰度128以下的像素全部变为黑色，灰度在128以上的像素全部变为白色。
map = imcomplement(map);   %二值取反

%起点坐标和目标点坐标[x, y]，分别对应列序号和行序号
q_start = [5, 5];
q_goal =  [45, 45];
%% 路径规划

tic  % 计时

[path, open_set, close_set] = Dijkstra(map, q_start, q_goal);%A*算法

toc
tt_set = [open_set; close_set];

% 计算路径长度
lengthofpath = 0;
[path_num, ~] = size(path);
for n = 2 : path_num
    
    lengthofpath = lengthofpath + norm(double(path(n-1, :)) - double(path(n, :)));
    
end

%% 画图
    imshow(int32(1 - map), []);
    title('A*');
    
    
    hold on;
    
    [setCount, ~] = size(tt_set);
    
    for ii = 1 : setCount
        plot(tt_set(ii, 2), tt_set(ii, 1),  'cyan.', 'linewidth', 1);

    end
    
    plot(q_start(2), q_start(1), 'rp', 'linewidth', 1);
    plot(q_goal(2), q_goal(1), 'r*', 'linewidth', 1);
    
    
    [pathCount, ~] = size(path);
    
    for ii = 1 : pathCount - 1
        plot(path(ii, 2), path(ii, 1), 'r.', 'linewidth', 1);

    end