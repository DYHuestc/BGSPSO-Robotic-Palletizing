%% 随机三维码垛环境生成程序（脚本，不是函数）
% 直接点击“运行”或在命令窗口输入 generate_pallet_environment。
% 无需选择场景1/2/3；障碍物集中在取货点与放货点之间，并优先阻挡直线。
% 此脚本需要与 run_palletizing.m 和八种算法放在同一目录下。
% MATLAB R2018a 兼容；输出scene结构与原21维优化/碰撞模型兼容。

%% ============== 一、在这里手动修改参数 ==========================
numRandomObstacles = 11;          % 随机障碍物数（固定输送机和托盘另计2个）
mapSeed = 20261027;               % 固定种子可复现同一张随机地图
maxTrialsPerObstacle = 2500;     % 每个障碍物最多随机尝试次数
minimumObstacleSpacing = 0.010;  % 障碍物间最小表面间距(m)
referenceSafetyGap = 0.034;      % 参考轨迹三段连杆和TCP的安全间隙(m)

% 【新增：起点-终点之间的障碍物布局控制】
% 沿取货点->放货点的连线采样，而不是围绕高空参考轨迹到处撒点。
corridorStartFraction = 0.20;    % 连线采样起点比例，避开取货工位
corridorEndFraction = 0.82;      % 连线采样终点比例，避开放货工位
corridorHalfWidth = 0.24;       % 垂直于取放连线的XY横向最大偏移(m)
innerCorridorProbability = 0.80; % 80%随机障碍集中在中轴附近的较窄区域
innerCorridorHalfWidth = 0.14;  % 内部集中区域的半宽(m)
requestedDirectBlockers = min(3,numRandomObstacles); % 【重点】尽量让3个障碍物实际截断起终点3D直线
                                   % 设为0可仅聚集而不强制截断直线

showReferencePath = true;        % 黑色虚线=安全的高位参考轨迹
showPickPlaceLine = true;        % 灰色点线=取货点与放货点间的直线
showObstacleLabels = false;      % 障碍物名称；多障碍时建议关闭
saveImages = true;              % 自动保存PNG、FIG图像
outputDpi = 600;

workspaceMin = [0.20 -0.77 0.00]; % 全局允许工作空间边界(m)
workspaceMax = [1.27  0.89 1.53];

% 尺寸范围(m)，建议不要大幅增加，以免没有可行绕行通道
postWidthRange = [0.07 0.18];
postHeightRange = [0.46 1.08];
shelfWidthRange = [0.11 0.30];
shelfHeightRange = [0.13 0.30];
beamLengthRange = [0.18 0.40];
beamWidthRange = [0.08 0.22];
beamHeightRange = [0.09 0.22];

%% ============== 二、输入检查及随机状态 ==========================
validateattributes(numRandomObstacles,{'numeric'},{'scalar','integer','>=',0,'<=',30});
validateattributes(mapSeed,{'numeric'},{'scalar','integer','>=',0,'<=',2147483647});
validateattributes(maxTrialsPerObstacle,{'numeric'},{'scalar','integer','>=',1});
assert(all(workspaceMax>workspaceMin),'workspaceMax必须大于workspaceMin');
assert(referenceSafetyGap>=0.030,'参考轨迹的间隙建议至少保留30mm的搜索缓冲');
assert(0<=corridorStartFraction && corridorStartFraction<corridorEndFraction && ...
    corridorEndFraction<=1,'取放连线参数须满足0<=start<end<=1');
assert(corridorHalfWidth>0 && innerCorridorHalfWidth>0 && ...
    innerCorridorHalfWidth<=corridorHalfWidth,'通道宽度设置错误');
assert(innerCorridorProbability>=0 && innerCorridorProbability<=1,...
    'innerCorridorProbability应在0与1之间');
validateattributes(requestedDirectBlockers,{'numeric'},{'scalar','integer','>=',0});
assert(requestedDirectBlockers<=numRandomObstacles,...
    '强制阻挡数量不能超过随机障碍物数量');

rng(mapSeed,'twister');

%% ============== 三、建立机器人工作单元（固定工位） =================
% 只有取放位置、输送机、托盘是固定工位；其余障碍全部随机生成。
scene=struct();
scene.id=1; % 内部编号，仅供随机种子及旧数据结构兼容，不代表场景模板
scene.name=sprintf('RandomMap_S%d_R%d',mapSeed,numRandomObstacles);
scene.description='Random obstacles concentrated between pick and place, with direct-line occlusion';
scene.mapSeed=mapSeed;
scene.mapTemplate=0;    % 0表示没有1/2/3预设障碍模板
scene.mapAddedCount=numRandomObstacles;
scene.robot=struct('base',[0 0 0],'shoulderHeight',.36,...
 'L1',.70,'L2',.66,'toolLength',.15,...
 'jointLower',[-2.75 -1.10 -2.90 -3.00],...
 'jointUpper',[2.75 2.25 -.16 2.50],...
 'velLimit',[1.65 1.55 1.70 2.50],...
 'accLimit',[5.0 4.7 5.2 7.0],...
 'jerkLimit',[48 45 48 65]);
scene.pick=[.88 -.46 .28];
scene.place=[.68 .50 .48];
scene.payloadRadius=.050;
scene.linkRadius=.025;
scene.clearanceRequired=.020;
scene.searchClearanceRequired=.030;
scene.searchJointLimitBuffer=.008;
scene.searchSpeedFactor=.98;
scene.searchAccelFactor=.96;
scene.searchJerkFactor=.94;
scene.nOpt=61;scene.nReport=61;scene.nVerify=181;
scene.weight=[.43 .16 .22 .19];
scene.scale=[6.0 2.0 3.0 .10];
scene.infeasibleGate=1000;
scene.constraintPenalty=200;
scene.violationScale=[.01 .01 .02 .04 .06 .005];
scene.obstacles=struct('name',{},'lo',{},'hi',{},'rgb',{});
% 固定基础设施：两种固定工位不计入numRandomObstacles。
scene.obstacles(1)=struct('name','Conveyor','lo',[.66 -.67 0],...
    'hi',[1.08 -.24 .15],'rgb',[.24 .58 .82]);
scene.obstacles(2)=struct('name','Pallet','lo',[.44 .30 0],...
    'hi',[.92 .76 .31],'rgb',[.85 .63 .37]);

% 7个路径节点（首尾固定；中间5点及6段时间优化），D=15+6=21。
p=scene.pick;q=scene.place;h=1.12;
scene.nominalWaypoints=[p;
 p+[0 0 .34];
 p+[-.035 .08 .60];
 [(p(1)+q(1))/2 .02 h];
 q+[.02 -.09 .56];
 q+[0 0 .30];
 q];
scene.nFree=5;scene.nSegments=6;
offLB=[-.17 -.19 -.14; -.22 -.23 -.23; -.28 -.28 -.24;...
       -.24 -.23 -.23; -.16 -.15 -.13];
offUB=[ .17  .19  .17;  .22  .23  .24;  .28  .28  .24;...
        .24  .23  .24;  .16  .15  .17];
scene.lb=[reshape(offLB',1,[]) repmat(.65,1,scene.nSegments)];
scene.ub=[reshape(offUB',1,[]) repmat(2.35,1,scene.nSegments)];
scene.dim=numel(scene.lb);
scene.xNominal=[zeros(1,15) repmat(1.35,1,6)];

%% ============== 四、独立参考轨迹计算 =============================
% 调用主程序内部的共用几何模型，只计算参考轨迹，不运行任何优化算法。
[initialCheck,referenceTr]=run_palletizing('map_reference',scene);
assert(initialCheck.SearchFeasible && initialCheck.VerifyFeasible,...
    '固定取放工位的参考轨迹不可行；请先检查工位几何设置');
fprintf('生成随机三维环境：随机障碍=%d，种子=%d，基础设施=%d\n',...
    numRandomObstacles,mapSeed,numel(scene.obstacles));

%% ============== 五、在取放连线之间随机生成障碍 ====================
% 不是固定模板；取放点与固定工位不变，障碍物位置、类型、尺寸均随种子随机。
% 优先用立柱和低位货架遮挡起终点之间的三维直线，其他障碍布在XY过渡通道。
% 遮挡直线并不等于遮挡安全的高位绕行轨迹；后者仍须通过三段连杆与TCP校验。
lineP=scene.pick;lineQ=scene.place;
lineD=lineQ-lineP;
lineXY=lineD(1:2);
lineLengthXY=norm(lineXY);
assert(lineLengthXY>1e-6,'取货点与放货点XY坐标太近，不能建立中间通道');
perpXY=[-lineXY(2) lineXY(1)]/lineLengthXY;
forcedCount=min(requestedDirectBlockers,numRandomObstacles);
directBlockCount=0;

for k=1:numRandomObstacles
    mustBlock=(k<=forcedCount);
    accepted=false;
    for trial=1:maxTrialsPerObstacle
        % 障碍类别：强制遮挡阶段只选立柱/低位货架，高横梁无法遮挡取放直线。
        if mustBlock
            kind=randi(2);
        else
            kind=randi(3);
        end

        % 位置：以起点->终点的连线作为主轴，在其左右两侧狭长区域内随机采样。
        % 强制遮挡用更小的侧向偏移，避免仅在通道外缘摆装饰障碍。
        if mustBlock
            u=0.29+0.43*rand;
            sideways=(2*rand-1)*0.045;
        else
            u=corridorStartFraction+...
                (corridorEndFraction-corridorStartFraction)*rand;
            if rand<innerCorridorProbability
                width=innerCorridorHalfWidth;
            else
                width=corridorHalfWidth;
            end
            sideways=(2*rand-1)*width;
        end
        pointOnLine=lineP+u*lineD;
        centerXY=pointOnLine(1:2)+sideways*perpXY;

        switch kind
            case 1  % 落地立柱：优先挡住中间低空直线
                dim=[postWidthRange(1)+diff(postWidthRange)*rand,...
                     postWidthRange(1)+diff(postWidthRange)*rand,...
                     postHeightRange(1)+diff(postHeightRange)*rand];
                lo=[centerXY-0.5*dim(1:2),0];
                label=sprintf('RandomPost_%02d',k);
                rgb=[.43 .48 .56];
            case 2  % 悬置货架：中部障碍可上下绕行
                dim=[shelfWidthRange(1)+diff(shelfWidthRange)*rand,...
                     shelfWidthRange(1)+diff(shelfWidthRange)*rand,...
                     shelfHeightRange(1)+diff(shelfHeightRange)*rand];
                if mustBlock
                    % 让货架高度覆盖起点至终点的三维直线在该位置的高度。
                    nominalZ=pointOnLine(3);
                    z0=nominalZ-dim(3)*(0.35+0.30*rand);
                    z0=max(.18,min(.74,z0));
                else
                    z0=.18+.65*rand;
                end
                lo=[centerXY-0.5*dim(1:2),z0];
                label=sprintf('RandomShelf_%02d',k);
                rgb=[.42 .55 .47];
            otherwise  % 顶部横梁：限制高位通路
                dim=[beamLengthRange(1)+diff(beamLengthRange)*rand,...
                     beamWidthRange(1)+diff(beamWidthRange)*rand,...
                     beamHeightRange(1)+diff(beamHeightRange)*rand];
                lo=[centerXY-0.5*dim(1:2),.87+.40*rand];
                label=sprintf('RandomBeam_%02d',k);
                rgb=[.64 .44 .29];
        end
        hi=lo+dim;
        if any(lo<workspaceMin-1e-12) || any(hi>workspaceMax+1e-12)
            continue;
        end

        % 严格避免候选障碍与固定工位/已放置随机障碍重叠。
        overlaps=false;
        for j=1:numel(scene.obstacles)
            old=scene.obstacles(j);
            if all(lo<old.hi+minimumObstacleSpacing) && ...
                    all(hi>old.lo-minimumObstacleSpacing)
                overlaps=true;break;
            end
        end
        if overlaps,continue;end

        % 用三维线段-轴对齐长方体的精确区间相交检测，而不是只看XY投影。
        % tEnter / tExit为起点到终点的线参数，交集非空表示直接通道被截断。
        tEnter=0;tExit=1;intersectsDirectLine=true;
        for d=1:3
            if abs(lineD(d))<1e-12
                if lineP(d)<lo(d) || lineP(d)>hi(d)
                    intersectsDirectLine=false;break;
                end
            else
                ta=(lo(d)-lineP(d))/lineD(d);
                tb=(hi(d)-lineP(d))/lineD(d);
                tEnter=max(tEnter,min(ta,tb));
                tExit=min(tExit,max(ta,tb));
                if tEnter>tExit
                    intersectsDirectLine=false;break;
                end
            end
        end
        intersectsDirectLine=intersectsDirectLine && ...
            tExit>0.10 && tEnter<0.90 && (tExit-tEnter)>1e-6;
        if mustBlock && ~intersectsDirectLine,continue;end

        % 保留原模型同一套连杆-障碍物距离，不让随机障碍破坏已验证的参考轨迹。
        candidateGap=run_palletizing('map_gap',referenceTr,lo,hi,scene);
        if candidateGap<referenceSafetyGap,continue;end

        scene.obstacles(end+1)=struct('name',label,'lo',lo,'hi',hi,'rgb',rgb); %#ok<SAGROW>
        accepted=true;
        directBlockCount=directBlockCount+double(intersectsDirectLine);
        fprintf('  %2d/%2d %-16s 直线阻挡=%d | 参考轨迹连杆间隙=%.3fm | 尝试=%d\n',...
            k,numRandomObstacles,label,intersectsDirectLine,candidateGap,trial);
        break;
    end
    if ~accepted
        error(['第%d/%d个随机障碍放置失败（已试%d次）。可能是通道太窄或',...
            '强制遮挡数过多。请减小requestedDirectBlockers、障碍数，',...
            '或适当增大corridorHalfWidth / 更换mapSeed。'],...
            k,numRandomObstacles,maxTrialsPerObstacle);
    end
end

% 再次统计各障碍物与3D取放直线的真实交集，供论文和环境图展示。
lineIntercepts=zeros(numRandomObstacles,2);
lineBlockFlags=false(numRandomObstacles,1);
for k=1:numRandomObstacles
    b=scene.obstacles(k+2);
    tEnter=0;tExit=1;hit=true;
    for d=1:3
        if abs(lineD(d))<1e-12
            if lineP(d)<b.lo(d) || lineP(d)>b.hi(d),hit=false;break;end
        else
            tA=(b.lo(d)-lineP(d))/lineD(d);
            tB=(b.hi(d)-lineP(d))/lineD(d);
            tEnter=max(tEnter,min(tA,tB));
            tExit=min(tExit,max(tA,tB));
            if tEnter>tExit,hit=false;break;end
        end
    end
    hit=hit && tExit>0.10 && tEnter<0.90 && (tExit-tEnter)>1e-6;
    if hit
        lineBlockFlags(k)=true;
        lineIntercepts(k,:)=[tEnter tExit];
    end
end
assert(sum(lineBlockFlags)>=forcedCount,'随机地图未达到设定的直线遮挡数');
% 已要求障碍物三维不重叠，直线交集区间理论上无重合（边界接触不计）。
directBlockCount=sum(lineBlockFlags);
blockedLineFraction=min(1,sum(max(0,lineIntercepts(:,2)-lineIntercepts(:,1))));
scene.mapDirectBlockers=directBlockCount;
scene.mapLineBlockedFraction=blockedLineFraction;
scene.mapCorridorHalfWidth=corridorHalfWidth;
fprintf('取放直线实际受阻：%d个随机障碍，相交长度比例=%.1f%%\n',...
        directBlockCount,100*blockedLineFraction);

%% ============== 六、验证并保存地图 ===============================
[finalCheck,referenceTr]=run_palletizing('map_reference',scene);
if ~(finalCheck.SearchFeasible && finalCheck.VerifyFeasible)
    error('最终随机地图未通过参考轨迹独立验证；当前地图不保存');
end
baseDir=fileparts(mfilename('fullpath'));
mapDir=fullfile(baseDir,'Maps');
if exist(mapDir,'dir')~=7,mkdir(mapDir);end
mapFile=fullfile(mapDir,sprintf('Random_S%d_R%d.mat',mapSeed,numRandomObstacles));
latestMap=fullfile(mapDir,'LatestRandomMap.mat');
meta=struct('Seed',mapSeed,'RandomObstacles',numRandomObstacles,...
    'TotalBoxes',numel(scene.obstacles),'SearchGap_m',finalCheck.SearchGap_m,...
    'VerifiedGap_m',finalCheck.VerifyGap_m,...
    'SearchReferenceFeasible',logical(finalCheck.SearchFeasible),...
    'DenseReferenceFeasible',logical(finalCheck.VerifyFeasible),...
    'DirectBlockers',directBlockCount,...
    'StraightLineBlockedFraction',blockedLineFraction,...
    'CorridorHalfWidth_m',corridorHalfWidth,...
    'GeneratedAt',datestr(now,'yyyy-mm-dd HH:MM:SS'));
save(mapFile,'scene','meta');
save(latestMap,'scene','meta');

% 保存障碍物数值坐标，便于复现实验与制表。
T=table(cell(numel(scene.obstacles),1),zeros(numel(scene.obstacles),1),...
 zeros(numel(scene.obstacles),1),zeros(numel(scene.obstacles),1),...
 zeros(numel(scene.obstacles),1),zeros(numel(scene.obstacles),1),...
 zeros(numel(scene.obstacles),1),...
 'VariableNames',{'Obstacle','Xmin','Ymin','Zmin','Xmax','Ymax','Zmax'});
for i=1:numel(scene.obstacles)
    b=scene.obstacles(i);
    T.Obstacle{i}=b.name;
    T.Xmin(i)=b.lo(1);T.Ymin(i)=b.lo(2);T.Zmin(i)=b.lo(3);
    T.Xmax(i)=b.hi(1);T.Ymax(i)=b.hi(2);T.Zmax(i)=b.hi(3);
end
% 新增CSV列：直接标记哪些随机障碍物真实挡住了三维取放直线。
T.BlocksDirectLine=zeros(height(T),1);
T.BlocksDirectLine(3:end)=double(lineBlockFlags);
writetable(T,fullfile(mapDir,sprintf('Random_S%d_R%d_Boxes.csv',mapSeed,numRandomObstacles)));

%% ============== 七、自动绘制三维环境和XY俯视图 =====================
fig=figure('Color','w','Name',scene.name,'Position',[80 80 1450 690]);
font='Times New Roman';
ax3=axes('Parent',fig,'Units','normalized','Position',[.075 .20 .405 .66]);
hold(ax3,'on');axis(ax3,'equal');box(ax3,'on');grid(ax3,'off');
ax2=axes('Parent',fig,'Units','normalized','Position',[.555 .20 .405 .66]);
hold(ax2,'on');axis(ax2,'equal');box(ax2,'on');grid(ax2,'off');
% 先画直连线，再画障碍物，让挡住直线的位置保持可见的遮挡关系。
if showPickPlaceLine
    plot3(ax3,[lineP(1) lineQ(1)],[lineP(2) lineQ(2)],...
        [lineP(3) lineQ(3)],':','Color',[.40 .40 .40],...
        'LineWidth',1.1,'DisplayName','Direct pick-place line');
    plot(ax2,[lineP(1) lineQ(1)],[lineP(2) lineQ(2)],':',...
        'Color',[.40 .40 .40],'LineWidth',1.1,...
        'DisplayName','Direct pick-place line');
end
faces=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
for k=1:numel(scene.obstacles)
    b=scene.obstacles(k);a=b.lo;z=b.hi;
    vertices=[a(1) a(2) a(3);z(1) a(2) a(3);...
      z(1) z(2) a(3);a(1) z(2) a(3);...
      a(1) a(2) z(3);z(1) a(2) z(3);...
      z(1) z(2) z(3);a(1) z(2) z(3)];
    patch('Parent',ax3,'Faces',faces,'Vertices',vertices,...
       'FaceColor',b.rgb,'FaceAlpha',.35,'EdgeColor',b.rgb,'LineWidth',.8,...
       'HandleVisibility','off');
    patch('Parent',ax2,'XData',[a(1) z(1) z(1) a(1)],...
       'YData',[a(2) a(2) z(2) z(2)],...
       'FaceColor',b.rgb,'FaceAlpha',.24,'EdgeColor',b.rgb,'LineWidth',.8,...
       'HandleVisibility','off');
    if showObstacleLabels
        txt='Post';
        if ~isempty(strfind(b.name,'Shelf')),txt='Shelf';end %#ok<STREMP>
        if ~isempty(strfind(b.name,'Beam')),txt='Beam';end %#ok<STREMP>
        if strcmp(b.name,'Conveyor'),txt='Conveyor';end
        if strcmp(b.name,'Pallet'),txt='Pallet';end
        center=(a+z)*.5;
        rot=30;if mod(k,2)==0,rot=-30;end
        text(ax2,center(1),center(2),txt,'FontName',font,'FontSize',8,...
            'Rotation',rot,'HorizontalAlignment','center',...
            'BackgroundColor','none','Interpreter','none','Clipping','on');
    end
end
if showReferencePath
    plot3(ax3,referenceTr.tcp(:,1),referenceTr.tcp(:,2),referenceTr.tcp(:,3),...
       'k--','LineWidth',1.6,'DisplayName','Reference path');
    plot(ax2,referenceTr.tcp(:,1),referenceTr.tcp(:,2),...
       'k--','LineWidth',1.6,'DisplayName','Reference path');
end
plot3(ax3,scene.pick(1),scene.pick(2),scene.pick(3),'p','Color',[.12 .46 .15],...
  'MarkerFaceColor',[.15 .68 .28],'MarkerSize',11,'DisplayName','Pick');
plot3(ax3,scene.place(1),scene.place(2),scene.place(3),'s',...
  'Color',[.60 .35 .02],'MarkerFaceColor',[.96 .72 .12],...
  'MarkerSize',10,'DisplayName','Place');
plot(ax2,scene.pick(1),scene.pick(2),'p','Color',[.12 .46 .15],...
  'MarkerFaceColor',[.15 .68 .28],'MarkerSize',11,'DisplayName','Pick');
plot(ax2,scene.place(1),scene.place(2),'s','Color',[.60 .35 .02],...
  'MarkerFaceColor',[.96 .72 .12],'MarkerSize',10,'DisplayName','Place');
view(ax3,37,25);
xlim(ax3,[-.20 1.30]);ylim(ax3,[-.86 1.00]);zlim(ax3,[0 1.67]);
xlim(ax2,[-.20 1.30]);ylim(ax2,[-.86 1.00]);
set(ax3,'FontName',font,'FontSize',11,'TickDir','in',...
    'XTick',linspace(-.2,1.3,6),'YTick',linspace(-.8,1,5),...
    'ZTick',linspace(0,1.6,5));
set(ax2,'FontName',font,'FontSize',11,'TickDir','in',...
    'XTick',linspace(-.2,1.3,6),'YTick',linspace(-.8,1,5));
xlabel(ax3,'X (m)');ylabel(ax3,'Y (m)');zlabel(ax3,'Z (m)');
xlabel(ax2,'X (m)');ylabel(ax2,'Y (m)');
title(ax3,'Randomized 3D obstacle environment','FontWeight','normal');
title(ax2,'XY top view','FontWeight','normal');
legend(ax3,'show','Location','southoutside','FontName',font,'FontSize',9);
legend(ax2,'show','Location','southoutside','FontName',font,'FontSize',9);
annotation(fig,'textbox',[.045 .89 .05 .04],'String','(a)',...
    'EdgeColor','none','FontName',font,'FontSize',12);
annotation(fig,'textbox',[.52 .89 .05 .04],'String','(b)',...
    'EdgeColor','none','FontName',font,'FontSize',12);
annotation(fig,'textbox',[.10 .04 .80 .035],'EdgeColor','none',...
    'HorizontalAlignment','center','FontName',font,'FontSize',9,...
    'String',sprintf('Seed %d | %d randomized + 2 fixed boxes | dense reference gap %.3f m',...
                  mapSeed,numRandomObstacles,finalCheck.VerifyGap_m));

if saveImages
   imageBase=fullfile(mapDir,sprintf('Random_S%d_R%d_Environment',mapSeed,numRandomObstacles));
   print(fig,[imageBase '.png'],'-dpng',sprintf('-r%d',outputDpi));
   savefig(fig,[imageBase '.fig']);
end

fprintf('\n随机环境生成完成！\n');
fprintf('总障碍物=%d（随机%d + 固定2）\n',numel(scene.obstacles),numRandomObstacles);
fprintf('MAT地图：%s\n',mapFile);
fprintf('默认地图：%s\n',latestMap);
fprintf('取放直线被%d个障碍截断，直线占据比例约%.1f%%\n',directBlockCount,100*blockedLineFraction);
fprintf('参考轨迹安全间隙：搜索=%.4fm，密集验证=%.4fm\n',...
    finalCheck.SearchGap_m,finalCheck.VerifyGap_m);
fprintf('接下来运行：run_palletizing([],5,30,150) 或 run_palletizing(mapFile,5,30,150)\n');
