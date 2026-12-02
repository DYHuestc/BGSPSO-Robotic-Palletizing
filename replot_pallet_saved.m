function replot_pallet_saved(outputDir)
% REPLOT_PALLET_SAVED: regenerate 5 figures WITHOUT optimization.
% Accept root Results_... folder, individual scene folder, or ExperimentData.mat.
% Revision: saved trajectory selection audit and physical joint-limit overlays.
% No optimization or modification of saved numerical data.
if nargin<1 || isempty(outputDir)
 baseDir=fileparts(mfilename('fullpath'));
 root=fullfile(baseDir,'Results_RandomPallet');
 if exist(root,'dir')~=7,error('No saved results found. Run run_palletizing first.');end
 d=dir(root);d=d([d.isdir]);d=d(~ismember({d.name},{'.','..'}));
 if isempty(d),error('No saved results found under %s',root);end
 [~,ix]=max([d.datenum]);outputDir=fullfile(root,d(ix).name);
end
if exist(outputDir,'file')==2
 [folder,base,ext]=fileparts(outputDir);
 if ~strcmpi([base ext],'ExperimentData.mat')
  error('Input file must be ExperimentData.mat');
 end
 folders={folder};
elseif exist(outputDir,'dir')==7
 if exist(fullfile(outputDir,'ExperimentData.mat'),'file')==2
  folders={outputDir};
 else
  D=dir(outputDir);folders={};
  for i=1:numel(D)
   if D(i).isdir && ~strcmp(D(i).name,'.') && ~strcmp(D(i).name,'..')
    folder=fullfile(outputDir,D(i).name);
    if exist(fullfile(folder,'ExperimentData.mat'),'file')==2
     folders{end+1}=folder; %#ok<AGROW>
    end
   end
  end
 end
else
 error('Result folder/file not found: %s',outputDir);
end
if isempty(folders)
 error('No ExperimentData.mat found in %s',outputDir);
end
colors=[.40 .40 .40;.85 .13 .13;.12 .47 .70;.99 .50 .04;...
        .17 .63 .17;.58 .40 .74;.55 .34 .29;.89 .47 .76];
for i=1:numel(folders)
 folder=folders{i};file=fullfile(folder,'ExperimentData.mat');
 s=load(file,'sc','names','cfg','scores','metrics','metricNames',...
        'curves','traj','runtime','selectedRun');
 % Normalize all legacy labels (years, Lite and V5) without
 % changing any stored objective values or trajectories.
 s.names=pallet_short_names(s.names);
 s.cfg.makeFigures=true;s.cfg.keepFiguresOpen=true;
 s.cfg.closePreviousSceneFigures=true;s.cfg.saveMatFigures=true;
 s.cfg.showRobotSnapshots=false;s.cfg.fig4ObjectiveYMin=.60;
 % Replot existing ExperimentData.mat with a 3-decimal mean label over each bar.
 % No change to optimization scores, error bars, or algorithm ordering.
 s.cfg.fig4BarValueLabels=true;
 s.cfg.fig4BarValueDecimals=3;
 % Apply updated figure settings also to pre-existing .mat results.
 s.cfg.fig3ShowXAxisTitle=false; % Fig03 omits the redundant Algorithm axis title.
 s.cfg.fig4ShowXAxisTitle=false;
 s.cfg.fig4YAxisTickDecimals=3; % Fig04 y-axis ticks: three decimal places.
 s.cfg.fig5SharedLegendTop=true;
 % Audit the stored selection against the original feasible-first rule.
 if isfield(s,'selectedRun'),selectedRun=s.selectedRun;else,selectedRun=[];end
 s.cfg.bestVerifiedSelection=auditSelection(s.scores,s.metrics,s.metricNames,s.traj,selectedRun,s.names);
 plot_pallet_results(s.sc,s.names,colors,s.scores,s.metrics,...
  s.metricNames,s.curves,s.traj,folder,s.cfg,s.runtime);
 exportAbbreviatedTables(folder);
end
fprintf('Replotted %d scenario(s); 5 figures each, all 8 category labels shown.\n',numel(folders));
end

function exportAbbreviatedTables(folder)
% Export a second CSV with abbreviated labels; original CSV remains intact.
files={'AllRuns_AllAlgorithms.csv','Summary_AllAlgorithms.csv',...
       'PairedStatistics.csv'};
for i=1:numel(files)
 source=fullfile(folder,files{i});
 if exist(source,'file')~=2,continue;end
 try
  T=readtable(source);
  if ~any(strcmp(T.Properties.VariableNames,'Algorithm')),continue;end
  T.Algorithm=pallet_short_names(T.Algorithm);
  [~,base,~]=fileparts(files{i});
  writetable(T,fullfile(folder,[base '_Abbreviated.csv']));
 catch err
  warning('Could not export abbreviated CSV for %s: %s',files{i},err.message);
 end
end
end

% ===== Plotting and all figure helper functions (formerly separate file) =====
function plot_pallet_results(sc,names,colors,scores,M,metricNames,curves,traj,outDir,cfg,runtime)
% PLOT_PALLET_RESULTS: FIVE figures ONLY, each metric compares ALL 8 methods.
% 01 = two path views with OUTSIDE panel letters (a)(b).
% 02 = SINGLE feasible-stage median convergence (the former Fig02-b).
% 03 = four feasible-only box panels; 04 = four mean+SD panels.
% Fig03/04 use concise metric labels and omit the redundant Algorithm x-title.
% 05 = four vertically stacked joint profiles (4x1), with OUTSIDE panel letters.
% Numerical axes use 4-6 major ticks; categorical axes show ALL 8 methods.
% All algorithm labels are abbreviated; underlying baselines are unchanged.
% Times New Roman; grids off; Fig04 discloses truncated y-axes.
if cfg.closePreviousSceneFigures,close all;end
% Normalize all legacy algorithm labels before generating figures.
% Names only; numerical data and the optimization code are not modified.
names=pallet_short_names(names);
font='Times New Roman';nAlg=numel(names);nRuns=size(scores,1);
algLabels=names;
%% 01: TWO VIEWS, same figure, all eight representative trajectories.
f=figure('Name',['All 8 trajectories - ',sc.name],...
 'Color','w','Visible','on','Position',[70 75 1450 710]);
ax1=axes('Parent',f,'Units','normalized','Position',[.070 .195 .425 .67]);ax=ax1;hold(ax,'on');noGrid(ax);box(ax,'on');axis(ax,'equal');
drawObstacles(ax,sc);
for k=1:nAlg
 P=traj{k}.tcp;
 isSafe=isfield(traj{k},'feasible') && traj{k}.feasible;
 lbl=names{k};ls=linestyle(k);width=2;
 if ~isSafe
   lbl=[lbl ' (NOT feasible)'];ls=':';width=1.1;
 end
 plot3(ax,P(:,1),P(:,2),P(:,3),'Color',colors(k,:),...
      'LineStyle',ls,'LineWidth',width,'DisplayName',lbl);
end
plot3(ax,sc.pick(1),sc.pick(2),sc.pick(3),'kp','MarkerSize',11,...
 'MarkerFaceColor',[.20 .70 .30],'HandleVisibility','off');
plot3(ax,sc.place(1),sc.place(2),sc.place(3),'ks','MarkerSize',10,...
 'MarkerFaceColor',[.96 .75 .11],'HandleVisibility','off');
bg=find(strcmp(names,'BGSPSO'),1);
assert(~isempty(bg),'BGSPSO not found in saved algorithm names.');
T5=traj{bg};
% The former three black polylines were V5 robot-arm pose snapshots,
% NOT optimized TCP trajectories. Hide them by default for a clean comparison.
if isfield(cfg,'showRobotSnapshots') && cfg.showRobotSnapshots
 idx=unique(round(linspace(1,numel(T5.time),3)));
 for j=1:numel(idx),drawArm(ax,T5,idx(j),j==1);end
end
xlabel(ax,'X (m)');ylabel(ax,'Y (m)');zlabel(ax,'Z (m)');
title(ax,'3D TCP trajectory comparison','FontWeight','normal');view(ax,37,25);
xlim(ax,[-.20 1.30]);ylim(ax,[-.86 1.0]);zlim(ax,[0 1.67]);
set(ax,'FontName',font,'FontSize',11,'TickDir','in');noGrid(ax);
setFiveNumericTicks(ax,'xyz');
legend(ax,'show','Interpreter','none','Location','southoutside','FontSize',10);
ax2=axes('Parent',f,'Units','normalized','Position',[.555 .195 .425 .67]);ax=ax2;hold(ax,'on');noGrid(ax);box(ax,'on');axis(ax,'equal');
for oo=1:numel(sc.obstacles)
 o=sc.obstacles(oo);u=o.lo;v=o.hi;
 patch(ax,[u(1) v(1) v(1) u(1)],[u(2) u(2) v(2) v(2)],o.rgb,...
  'FaceAlpha',.10,'EdgeColor',o.rgb,'LineWidth',.8,'HandleVisibility','off');
end
% Descriptive obstacle labels are tilted and contain no numeric IDs.
drawObstacleLabels(ax,sc,font);
for k=1:nAlg
 P=traj{k}.tcp;ls=linestyle(k);width=1.8;
 if ~traj{k}.feasible,ls=':';width=1;end
 plot(ax,P(:,1),P(:,2),'Color',colors(k,:),'LineStyle',ls,...
  'LineWidth',width,'HandleVisibility','off');
end
plot(ax,sc.pick(1),sc.pick(2),'kp','MarkerFaceColor',[.20 .70 .30],...
 'MarkerSize',10,'HandleVisibility','off');
plot(ax,sc.place(1),sc.place(2),'ks','MarkerFaceColor',[.96 .75 .11],...
 'MarkerSize',10,'HandleVisibility','off');
xlabel(ax,'X (m)');ylabel(ax,'Y (m)');title(ax,'XY top-view comparison','FontWeight','normal');
xlim(ax,[-.20 1.30]);ylim(ax,[-.86 1.0]);
set(ax,'FontName',font,'FontSize',11,'TickDir','in');
setFiveNumericTicks(ax,'xy');
% Panel markers in normalized FIGURE space, outside both axes (SCI style).
% They do not move with 3D rotation or overlap trajectory data.
drawnow;
addPanelLabel(f,ax1,'(a)',font);
addPanelLabel(f,ax2,'(b)',font);
if all(cfg.bestVerifiedSelection)
 selectionNote='Each trajectory minimizes J among independently verified feasible runs of its algorithm.';
else
 selectionNote='Saved trajectories; best-feasible selection confirmed only for audited runs. Infeasible paths are marked.';
end
annotation(f,'textbox',[.045 .012 .91 .036],...
 'String',selectionNote,'EdgeColor','none','FontName',font,...
 'FontSize',10,'HorizontalAlignment','center','Interpreter','none');
saveFigure(f,outDir,'01_AllAlgorithms_3D_and_XY',cfg);

%% 02: SINGLE feasible-stage convergence (formerly right panel b).
% The raw optimizer traces include hard infeasibility penalties (~1000).
% Mask only values >= sc.infeasibleGate; NEVER replace them by zero.
% Each plotted trace is the median best-so-far across independent runs.
f=figure('Name',['Feasible-stage convergence - ',sc.name],...
 'Color','w','Visible','on','Position',[100 90 1250 620]);
nIter=cfg.Max_iterations;
medianCurves=nan(nAlg,nIter);
for a=1:nAlg
 C=nan(nRuns,nIter);
 for r=1:nRuns
  cr=curves{r,a};
  C(r,:)=reshape(cr,1,[]);
 end
 medianCurves(a,:)=median(C,1);
end
ax=axes('Parent',f,'Position',[.085 .16 .73 .75]);
hold(ax,'on');box(ax,'on');noGrid(ax);
feasibleVals=[];
for a=1:nAlg
 y=medianCurves(a,:);
 y(~isfinite(y) | y>=sc.infeasibleGate)=NaN;
 feasibleVals=[feasibleVals,y(isfinite(y))]; %#ok<AGROW>
 plot(ax,1:nIter,y,'Color',colors(a,:),...
  'LineStyle',linestyle(a),'LineWidth',1.9,'DisplayName',names{a});
end
set(ax,'YScale','linear','FontName',font,'FontSize',11,'TickDir','in');
xlim(ax,[1 max(2,nIter)]);
xlabel(ax,'Iterations');ylabel(ax,'Median feasible-stage objective J');
title(ax,'Feasible-stage convergence','FontWeight','normal');
if ~isempty(feasibleVals)
 setTightY(ax,feasibleVals,NaN);
else
 ylim(ax,[0 1]);
 text(ax,.50,.50,'No feasible-stage median reached',...
  'Units','normalized','HorizontalAlignment','center',...
  'FontName',font,'FontSize',11,'Color',[.50 .15 .15]);
end
setFiveNumericTicks(ax,'y');
set(ax,'XTick',unique(round(linspace(1,max(2,nIter),5))));noGrid(ax);
legend(ax,'show','Location','eastoutside','FontSize',11,'Interpreter','none');
annotation(f,'textbox',[.08 .012 .84 .038],...
 'String','Only feasible-stage median objective values are displayed; infeasible penalty values are omitted, not rescaled.',...
 'EdgeColor','none','FontName',font,'FontSize',9,'HorizontalAlignment','center');
saveFigure(f,outDir,'02_Convergence_AllAlgorithms',cfg);

%% 03 and 04: FOUR high-value metrics, 8 algorithms in EACH panel.
% Engineering rule: INFEASIBLE results never count as successful J,
% transfer time, path length or jerk. No verified feasible run -> N/A.
verified=slice(M,15)>.5;
coreMetrics={maskFeasible(scores,verified),...
             maskFeasible(slice(M,2),verified),...
             maskFeasible(slice(M,3),verified),...
             maskFeasible(slice(M,5),verified)};
metricLabels={'Objective function value','Transfer time (s)',...
 'TCP path length (m)','Normalized jerk index'};
% Fig03: four 2-by-2 box panels, with all eight algorithms.
f=figure('Name',['Four-metric boxplot comparison - ',sc.name],...
 'Color','w','Visible','on','Position',[60 55 1450 900]);
axes03=cell(1,4);
for j=1:4
 ax=axes('Parent',f,'Position',panelPosition(j));
 axes03{j}=ax;hold(ax,'on');box(ax,'on');noGrid(ax);
 V=coreMetrics{j};
 drawBoxGroup(ax,V,colors);
 setTightY(ax,V(:),NaN);
 decorateMetric(ax,metricLabels{j},font,algLabels,false);
 title(ax,metricLabels{j},'FontName',font,'FontWeight','normal','FontSize',11);
 setFiveNumericTicks(ax,'y');
end
drawnow;
for j=1:4,addPanelLabel(f,axes03{j},sprintf('(%c)',char('a'+j-1)),font);end
annotation(f,'textbox',[.065 .008 .88 .027],...
 'String','Metrics include independently verified feasible runs only; success rates are reported in CSV tables.',...
 'EdgeColor','none','FontName',font,'FontSize',8.5,'HorizontalAlignment','center');
saveFigure(f,outDir,'03_Four_CoreMetrics_Boxplots_8Algorithms',cfg);

% Fig04: four mean +/- SD bar panels. Each panel includes all 8 algorithms.
f=figure('Name',['Four-metric means - ',sc.name],...
 'Color','w','Visible','on','Position',[80 65 1450 900]);
axes04=cell(1,4);
for j=1:4
 ax=axes('Parent',f,'Position',panelPosition(j));
 axes04{j}=ax;hold(ax,'on');box(ax,'on');noGrid(ax);
 V=coreMetrics{j};[mu,sd,nValid]=columnStats(V);
 hb=bar(ax,1:nAlg,mu,.63,'FaceColor','flat','EdgeColor',[.28 .28 .28]);
 hb.CData=colors;
 errorbar(ax,1:nAlg,mu,sd,'k.','LineWidth',.9,'CapSize',5);
 decorateMetric(ax,metricLabels{j},font,algLabels,false);
 title(ax,metricLabels{j},'FontName',font,'FontWeight','normal','FontSize',11);
 preferredLower=NaN;
 if j==1
  if isfield(cfg,'fig4ObjectiveYMin'),preferredLower=cfg.fig4ObjectiveYMin;
  else,preferredLower=.60;end
 end
 setTightY(ax,[mu-sd,mu+sd],preferredLower);
 % Put numeric mean labels above the SD whiskers; never label infeasible N/A bars.
 if ~isfield(cfg,'fig4BarValueLabels') || cfg.fig4BarValueLabels
  decimals=3;
  if isfield(cfg,'fig4BarValueDecimals'),decimals=cfg.fig4BarValueDecimals;end
  addBarValueLabels(ax,mu,sd,nValid,font,decimals);
 end
 setFiveNumericTicks(ax,'y');
 % Figure 04 uses the configured precision for ALL four Y-axis tick labels.
 % Mean/SD bars and the three-decimal bar-top annotations are unchanged.
 yDecimals=3;
 if isfield(cfg,'fig4YAxisTickDecimals'),yDecimals=cfg.fig4YAxisTickDecimals;end
 formatYAxisTicks(ax,yDecimals);noGrid(ax);
 for k=1:nAlg
  if nValid(k)==0
   yl=ylim(ax);
   text(ax,k,yl(1)+.04*(yl(2)-yl(1)),'N/A',...
    'HorizontalAlignment','center','VerticalAlignment','bottom',...
    'FontSize',8,'FontName',font,'Color',[.55 .15 .15],'Rotation',90);
  end
 end
end
drawnow;
for j=1:4,addPanelLabel(f,axes04{j},sprintf('(%c)',char('a'+j-1)),font);end
annotation(f,'textbox',[.06 .008 .88 .027],...
 'String','Y-axes are truncated; bars show mean and SD for verified feasible runs only. See CSV for success rates.',...
 'EdgeColor','none','FontName',font,'FontSize',8.5,'HorizontalAlignment','center');
saveFigure(f,outDir,'04_Four_CoreMetrics_MeanStd_8Algorithms',cfg);

%% 05: Joint profiles (4 rows x 1 column) with original physical limits.
% Limits are taken directly from the archived scene, not the tightened
% optimization/search constraints. Actual data are not rescaled.
f=figure('Name',['BGSPSO joint verification - ',sc.name],...
 'Color','w','Visible','on','Position',[100 50 860 1180]);
profiles={T5.q,T5.qd,T5.qdd,T5.qddd};
ylabels={'Position (rad)','Velocity (rad/s)','Acceleration (rad/s^2)',...
  'Jerk (rad/s^3)'};
headings={'Joint position','Joint velocity','Joint acceleration','Joint jerk'};
r=sc.robot;
lowLimits={r.jointLower(:)',-abs(r.velLimit(:)'),... 
           -abs(r.accLimit(:)'),-abs(r.jerkLimit(:)')};
upLimits={r.jointUpper(:)',abs(r.velLimit(:)'),... 
          abs(r.accLimit(:)'),abs(r.jerkLimit(:)')};
for j=1:4
 assert(numel(lowLimits{j})==4 && numel(upLimits{j})==4 && ...
  all(isfinite([lowLimits{j} upLimits{j}])) && ...
  all(lowLimits{j}<upLimits{j}),'Invalid saved joint limits.');
 assert(size(profiles{j},2)==4 && size(profiles{j},1)==numel(T5.time),...
  'Saved joint profile dimensions are inconsistent.');
end

lineColors=[.12 .47 .70;.85 .13 .13;.17 .63 .17;.58 .40 .74];
axes05=cell(1,4);
sharedJointLines=gobjects(1,4); % Line handles for ONE figure-level color legend.
for j=1:4
 ax=axes('Parent',f,'Position',jointPanelPosition(j));
 axes05{j}=ax;hold(ax,'on');box(ax,'on');noGrid(ax);
 % Draw constraint lines first; the actual profiles remain in foreground.
 % Identical limits (e.g. Joint 1 and Joint 3 jerk) coincide physically.
 for k=1:4
   plot(ax,[0 T5.totalTime],repmat(lowLimits{j}(k),1,2),'--',...
     'Color',lineColors(k,:),'LineWidth',1.05,'HandleVisibility','off');
   plot(ax,[0 T5.totalTime],repmat(upLimits{j}(k),1,2),'--',...
     'Color',lineColors(k,:),'LineWidth',1.05,'HandleVisibility','off');
 end
 for k=1:4
   hLine=plot(ax,T5.time,profiles{j}(:,k),'Color',lineColors(k,:),...
     'LineWidth',1.7,'DisplayName',sprintf('Joint %d',k));
   if j==1,sharedJointLines(k)=hLine;end
 end
 xlabel(ax,'Time (s)');ylabel(ax,ylabels{j});
 title(ax,headings{j},'FontWeight','normal');
 set(ax,'FontName',font,'FontSize',11,'TickDir','in');
 xlim(ax,[0 T5.totalTime]);
 % Include both actual profiles and all physical limits in the Y range.
 yy=[profiles{j}(:);lowLimits{j}(:);upLimits{j}(:)];
 yy=yy(isfinite(yy));
 if j==1
  lo=min(yy);hi=max(yy);pad=.07*max(hi-lo,1e-4);
  ylim(ax,[lo-pad hi+pad]);
 else
  peak=max(max(abs(yy)),1e-4);
  ylim(ax,[-1.08*peak 1.08*peak]);
 end
 setFiveNumericTicks(ax,'xy');noGrid(ax);
end
% Figure-level shared legend: Joint 1..4 apply to ALL four subplots.
% The first panel supplies representative line handles; the legend itself
% is centered at the top of the whole figure, outside all axes.
lgd=legend(axes05{1},sharedJointLines,...
 {'Joint 1','Joint 2','Joint 3','Joint 4'},...
 'Orientation','horizontal','Location','none',...
 'FontName',font,'FontSize',10,'Interpreter','none','Box','off');
% NumColumns is version-dependent; horizontal orientation is R2018a-safe.
if isprop(lgd,'NumColumns'),set(lgd,'NumColumns',4);end
set(lgd,'Units','normalized','Position',[.20 .950 .60 .032]);
% Keep the four chart positions fixed even on releases that resize the
% first axes when a legend is created.
for j=1:4
 set(axes05{j},'Units','normalized','Position',jointPanelPosition(j));
end
drawnow;
for j=1:4,addPanelLabel(f,axes05{j},sprintf('(%c)',char('a'+j-1)),font);end
peakVel=max(max(bsxfun(@rdivide,abs(T5.qd),sc.robot.velLimit)));
peakAcc=max(max(bsxfun(@rdivide,abs(T5.qdd),sc.robot.accLimit)));
peakJerk=max(max(bsxfun(@rdivide,abs(T5.qddd),sc.robot.jerkLimit)));
if ~isfield(T5,'feasible') || ~T5.feasible
 status='BGSPSO: saved trajectory NOT verified feasible';
elseif cfg.bestVerifiedSelection(bg)
 status='BGSPSO: best independently verified feasible run';
else
 status='BGSPSO: saved feasible trajectory (selection not confirmed)';
end
msg=sprintf('Peak/limit ratios: velocity %.3f, acceleration %.3f, jerk %.3f',...
 peakVel,peakAcc,peakJerk);
annotation(f,'textbox',[.035 .060 .93 .020],...
 'String','Solid: joint profiles; dashed: physical lower and upper limits.',...
 'EdgeColor','none','FontName',font,'HorizontalAlignment','center','FontSize',10);
annotation(f,'textbox',[.035 .038 .93 .020],...
 'String',status,'EdgeColor','none','FontName',font,...
 'HorizontalAlignment','center','FontSize',10,'Interpreter','none');
annotation(f,'textbox',[.035 .016 .93 .020],...
 'String',msg,'EdgeColor','none','FontName',font,...
 'HorizontalAlignment','center','FontSize',10,'Interpreter','none');
set(f,'PaperPositionMode','auto');
saveFigure(f,outDir,'05_BGSPSO_JointMotion_Verification',cfg);
fprintf('  Exported 5 figures for %s (4 core metrics in Fig03 & Fig04).\n',sc.name);
end

function ok=auditSelection(scores,M,metricNames,traj,selectedRun,names)
% Verify the stored run index without reoptimizing or changing trajectories.
nAlg=numel(names);ok=false(1,nAlg);
ix=find(strcmp(metricNames,'VerifyFeasible'),1);
if isempty(ix) || numel(selectedRun)~=nAlg
 warning('Saved run-selection metadata is missing; best-run claims withheld.');
 return;
end
for k=1:nAlg
 valid=find(M(:,k,ix)>.5 & isfinite(scores(:,k)));
 ir=selectedRun(k);
 if isempty(valid) || ~isscalar(ir) || ~isfinite(ir) || ~ismember(ir,valid)
  warning('Best verified feasible selection not confirmed for %s.',names{k});
  continue;
 end
 best=min(scores(valid,k));
 tol=32*eps(max(1,abs(best)));
 ok(k)=isfield(traj{k},'feasible') && logical(traj{k}.feasible) && ...
       abs(scores(ir,k)-best)<=tol;
 if ~ok(k),warning('Saved trajectory selection not confirmed for %s.',names{k});end
end
end

function v=slice(M,j)
v=M(:,:,j);
end
function V=maskFeasible(A,verified)
V=A;V(~verified)=NaN;
end
function [mu,sd,counts]=columnStats(A)
counts=sum(isfinite(A),1);mu=nan(1,size(A,2));sd=zeros(1,size(A,2));
for i=1:size(A,2)
 v=A(isfinite(A(:,i)),i);
 if ~isempty(v)
   mu(i)=mean(v);
   if numel(v)>1,sd(i)=std(v,0);end
 end
end
end
function formatYAxisTicks(ax,decimals)
% Enforce fixed decimal digits on Y ticks; compatible with MATLAB R2018a.
assert(isnumeric(decimals) && isscalar(decimals) && ...
    isfinite(decimals) && decimals>=0 && decimals<=8 && decimals==floor(decimals), ...
    'fig4YAxisTickDecimals must be an integer between 0 and 8.');
ticks=get(ax,'YTick');
fmt=sprintf('%%.%df',decimals);
labels=arrayfun(@(v)sprintf(fmt,v),ticks,'UniformOutput',false);
set(ax,'YTickLabel',labels);
end

function addBarValueLabels(ax,mu,sd,nValid,font,decimals)
% 3-decimal (by default) mean labels on Fig04, above error-bar caps.
% The labels are transparent and the y-axis gets extra headroom if needed.
valid=(nValid>0)&isfinite(mu);
if ~any(valid),return;end
if ~isscalar(decimals) || ~isfinite(decimals) || decimals<0 || decimals>8 || decimals~=floor(decimals)
 error('fig4BarValueDecimals must be an integer between 0 and 8.');
end
yl=ylim(ax);
span=yl(2)-yl(1);
if ~isfinite(span) || span<=0,span=1;end
sdev=sd;
sdev(~isfinite(sdev))=0;
sdev=max(0,sdev);
yText=mu+sdev+0.025*span;
% Reserve ~9%% of the original axis height above the label positions.
requiredTop=max(yText(valid))+0.09*span;
if requiredTop>yl(2)
 ylim(ax,[yl(1) requiredTop]);
end
format=sprintf('%%.%df',decimals);
for k=find(valid)
 text(ax,k,yText(k),sprintf(format,mu(k)),...
  'HorizontalAlignment','center','VerticalAlignment','bottom',...
  'FontName',font,'FontSize',10,'FontWeight','normal',...
  'Color',[.12 .12 .12],'BackgroundColor','none',...
  'Interpreter','none','Clipping','on','HandleVisibility','off');
end
end

function addPanelLabel(fig,ax,symbol,font)
% Label is outside the AXES, to its upper-left, in FIGURE coordinates.
old=get(ax,'Units');set(ax,'Units','normalized');p=get(ax,'Position');
set(ax,'Units',old);
x=max(.004,p(1)-.040);
y=min(.944,p(2)+p(4)+.012);
annotation(fig,'textbox',[x y .065 .040],'String',symbol,...
 'EdgeColor','none','FontName',font,'FontSize',15,...
 'FontWeight','normal','HorizontalAlignment','left',...
 'VerticalAlignment','middle','FitBoxToText','off');
end
function pos=panelPosition(j)
% Compact 2x2 layout: 7%% horizontal gap; room retained for right Y labels.
if mod(j,2)==1,x=.085;else,x=.555;end
if j<=2,y=.635;else,y=.215;end
pos=[x y .400 .270];
end
function pos=jointPanelPosition(j)
% Portrait 4x1 layout: identical widths/heights and aligned time axes.
% Top band for shared legend; bottom band for verification annotations.
% Vertical gaps accommodate titles, ticks, time labels and panel letters.
x=.135;w=.815;h=.150;
y=.755-(j-1)*.210;
pos=[x y w h];
end
function setFiveNumericTicks(ax,which)
% Set 4-6 readable major ticks (prefer 5) with round numerical values.
if any(which=='x'),r=xlim(ax);set(ax,'XTick',niceTickLocations(r));end
if any(which=='y'),r=ylim(ax);set(ax,'YTick',niceTickLocations(r));end
if any(which=='z'),r=zlim(ax);set(ax,'ZTick',niceTickLocations(r));end
end
function ticks=niceTickLocations(limits)
lo=limits(1);hi=limits(2);
if ~isfinite(lo) || ~isfinite(hi) || hi<=lo
 ticks=limits;return;
end
rough=(hi-lo)/4;
pow=10^floor(log10(rough));
bases=[.5 1 1.25 1.5 2 2.5 3 4 5 6 8 10 12.5 15 20 25];
steps=unique(bases*pow);
best=Inf;ticks=[];
for k=1:numel(steps)
 step=steps(k);
 first=ceil(lo/step-1e-10);
 last=floor(hi/step+1e-10);
 count=last-first+1;
 if count<4 || count>6,continue;end
 vals=(first:last)*step;
 % Prefer 5 marks, then coverage and simple round tick spacing.
 quality=abs(count-5)+.05*((vals(1)-lo)+(hi-vals(end)))/(hi-lo);
 if quality<best
  best=quality;ticks=vals;
 end
end
if isempty(ticks),ticks=linspace(lo,hi,5);end
end
function ls=linestyle(k)
styles={'-','-','--','-.',':','--','-.',':'};
ls=styles{k};
end
function decorateMetric(ax,caption,font,labels,showXAxisTitle)
% Categorical axis: ALWAYS label all 8 methods. Figure 04 deliberately
% omits the redundant word 'Algorithm' below the algorithm tick labels.
% Figure 03 and Figure 04 both omit the redundant x-axis title.
if nargin<5 || isempty(showXAxisTitle),showXAxisTitle=true;end
nAlg=numel(labels);
set(ax,'XTick',1:nAlg,'XTickLabel',labels,'XLim',[.5 nAlg+.5],...
 'XTickLabelRotation',42,'FontName',font,'FontSize',11,'TickDir','in');
if showXAxisTitle
 xlabel(ax,'Algorithm','FontName',font,'FontSize',10);
else
 xlabel(ax,'');
end
ylabel(ax,caption,'FontName',font,'FontSize',10);
end
function drawBoxGroup(ax,A,colors)
for i=1:size(A,2)
 vals=sort(A(:,i));vals=vals(isfinite(vals));
 if isempty(vals),continue;end
 q1=qtile(vals,.25);med=qtile(vals,.50);q3=qtile(vals,.75);
 dist=q3-q1;
 lo=vals(find(vals>=q1-1.5*dist,1,'first'));
 hi=vals(find(vals<=q3+1.5*dist,1,'last'));
 col=colors(i,:);dw=.28;
 patch(ax,[i-dw i+dw i+dw i-dw],[q1 q1 q3 q3],col,...
   'FaceAlpha',.17,'EdgeColor',col,'LineWidth',1.4);
 plot(ax,[i-dw i+dw],[med med],'-','Color',col,'LineWidth',2.2);
 plot(ax,[i i],[lo q1],'-','Color',col,'LineWidth',1.2);
 plot(ax,[i i],[q3 hi],'-','Color',col,'LineWidth',1.2);
 plot(ax,[i-dw/2 i+dw/2],[lo lo],'-','Color',col,'LineWidth',1.2);
 plot(ax,[i-dw/2 i+dw/2],[hi hi],'-','Color',col,'LineWidth',1.2);
 % No extra mean diamonds or outlier symbols; raw values remain in CSV.
end
end
function a=qtile(v,p)
n=numel(v);r=1+(n-1)*p;k=floor(r);
if k>=n,a=v(end);else,a=v(k)+(r-k)*(v(k+1)-v(k));end
end
function drawObstacles(ax,sc)
for i=1:numel(sc.obstacles)
 b=sc.obstacles(i);a=b.lo;z=b.hi;
 V=[a(1) a(2) a(3);z(1) a(2) a(3);z(1) z(2) a(3);a(1) z(2) a(3);...
    a(1) a(2) z(3);z(1) a(2) z(3);z(1) z(2) z(3);a(1) z(2) z(3)];
 F=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
 patch(ax,'Faces',F,'Vertices',V,'FaceColor',b.rgb,'FaceAlpha',.18,...
  'EdgeColor',b.rgb,'LineWidth',.7,'HandleVisibility','off');
end
end
function drawObstacleLabels(ax,sc,font)
% Short engineering names are tilted to remain distinguishable in the XY view.
for i=1:numel(sc.obstacles)
 o=sc.obstacles(i);nm=lower(o.name);
 if contains(nm,'randompost'), label='Post';
 elseif contains(nm,'randomshelf'), label='Shelf';
 elseif contains(nm,'randombeam'), label='Beam';
 elseif contains(nm,'conveyor'), label='Conveyor';
 elseif contains(nm,'palletapproach'), label='Pallet approach';
 elseif contains(nm,'palletside'), label='Pallet-side shelf';
 elseif strcmp(nm,'pallet'), label='Pallet';
 elseif contains(nm,'divider'), label='Divider';
 elseif contains(nm,'mast'), label='Mast';
 elseif contains(nm,'westlower'), label='West shelf';
 elseif contains(nm,'pickupside'), label='Pickup shelf';
 elseif contains(nm,'transfer'), label='Transfer shelf';
 elseif contains(nm,'north'), label='North shelf';
 elseif contains(nm,'overhang'), label='Overhang';
 elseif contains(nm,'return'), label='Return shelf';
 elseif contains(nm,'crossbeam') || contains(nm,'beam'), label='Crossbeam';
 elseif contains(nm,'guardpost'), label='Guard post';
 elseif contains(nm,'safetypost'), label='Safety post';
 elseif contains(nm,'mazepost'), label='Maze post';
 elseif contains(nm,'outerpick'), label='Outer shelf';
 else, label=strrep(o.name,'_',' ');
 end
 c=(o.lo+o.hi)/2;
 % Small deterministic offsets reduce overlap among labels at nearby XY locations.
 dx=.012*cos(1.7*i); dy=.014*sin(1.7*i);
 angle=32;if mod(i,2)==0,angle=-32;end
 text(ax,c(1)+dx,c(2)+dy,label,'Rotation',angle,'FontName',font,...
   'FontSize',7.5,'Color',[.15 .15 .15],'HorizontalAlignment','center',...
   'VerticalAlignment','middle','BackgroundColor','none',...
   'Clipping','on','Interpreter','none','HandleVisibility','off');
end
end
function noGrid(ax)
% Disable all major/minor grids for clean journal-style figures.
grid(ax,'off');
set(ax,'XGrid','off','YGrid','off','ZGrid','off',...
 'XMinorGrid','off','YMinorGrid','off','ZMinorGrid','off');
end
function setTightY(ax,raw,preferredLower)
% Zoom to actual finite data, leaving enough room for error bars.
% If preferredLower (e.g. 0.60) is below ALL plotted values, use it.
raw=raw(:);raw=raw(isfinite(raw));
if isempty(raw),return;end
lo=min(raw);hi=max(raw);
spread=hi-lo;
if spread<=max(1e-10,1e-7*max(abs([lo hi])))
 spread=max(.025*max(abs([lo hi])),1e-4);
end
lower=lo-.16*spread;
upper=hi+.16*spread;
if nargin>=3 && isfinite(preferredLower) && preferredLower<lo
 lower=preferredLower;
end
if lo>=0 && lower<0,lower=max(0,lo-.2*spread);end
if ~(upper>lower),upper=lower+spread;end
ylim(ax,[lower upper]);
end
function drawArm(ax,T,k,showLegend)
% Optional light-grey V5 robot pose snapshot, not a TCP trajectory.
P=[T.shoulder(k,:);T.elbow(k,:);T.wrist(k,:);T.tcp(k,:)];
if showLegend,vis='on';else,vis='off';end
plot3(ax,P(:,1),P(:,2),P(:,3),'o-','Color',[.64 .64 .64],...
 'LineWidth',.8,'MarkerSize',2.5,'HandleVisibility',vis,...
 'DisplayName','Robot poses (BGSPSO: start / middle / end)');
end
function saveFigure(f,outDir,name,cfg)
figPath=fullfile(outDir,[name '.fig']);
if cfg.saveMatFigures
 try,savefig(f,figPath);catch e,warning('Savefig: %s',e.message);end
end
pngPath=fullfile(outDir,[name '.png']);
try
 print(f,pngPath,'-dpng','-r600');
catch
 saveas(f,pngPath);
end
try
 set(f,'PaperPositionMode','auto');
 print(f,fullfile(outDir,[name '.pdf']),'-dpdf','-painters','-bestfit');
catch err
 warning('Vector export failed: %s',err.message);
end
if ~cfg.keepFiguresOpen,close(f);end
end

% ===== Algorithm label normalization (formerly separate file) =====
function names=pallet_short_names(names)
% Preserve saved algorithm identities exactly.
if isstring(names), names=cellstr(names); end
if ischar(names), names={names}; end
assert(iscell(names),'Expected cell array of algorithm names');
end
