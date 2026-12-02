function varargout=run_palletizing(mapSource,nRuns,searchAgents,maxIterations,mapSeed)
% RUN_PALLETIZING - Eight-method comparison on a user-generated random map.
% First RUN the SCRIPT generate_pallet_environment.m (no arguments required).
% Then use run_palletizing() to load Maps/LatestRandomMap.mat automatically.
%   run_palletizing(mapFile,30,30,150)   % 30 repeated optimization experiments
%
% Internal utilities for the map SCRIPT (do NOT launch the optimizers):
%   [check,tr]=run_palletizing('map_reference',scene);
%   gap=run_palletizing('map_gap',tr,lo,hi,scene);
%
% A single map is shared across ALL eight methods and ALL repetitions.
% MATLAB R2018a compatible; no nonstandard toolboxes required.

if nargin>=1 && (ischar(mapSource)||isstring(mapSource))
    service=lower(char(mapSource));
    if strcmp(service,'map_reference')
        if nargin<2,error('map_reference needs a scene struct');end
        scene=nRuns;
        [~,ms]=pallet_engine('objective',scene.xNominal,scene,scene.nOpt,false);
        [~,mv,tr]=pallet_engine('objective',scene.xNominal,scene,scene.nVerify,true);
        check=struct('SearchFeasible',logical(ms.Feasible),...
            'VerifyFeasible',logical(mv.Feasible),...
            'SearchGap_m',ms.MinObstacleClearance_m,...
            'VerifyGap_m',mv.MinObstacleClearance_m,...
            'MaxConstraintViolation',mv.MaxConstraintViolation);
        varargout={check,tr};return;
    elseif strcmp(service,'map_gap')
        if nargin<5,error('map_gap needs trajectory, box lo/hi and scene');end
        varargout{1}=minEnvelopeGap(nRuns,searchAgents,maxIterations,mapSeed);
        return;
    end
end
clc;
baseDir=fileparts(mfilename('fullpath'));
if nargin<1 || isempty(mapSource)
    mapSource=fullfile(baseDir,'Maps','LatestRandomMap.mat');
end
if nargin<2 || isempty(nRuns),nRuns=30;end
if nargin<3 || isempty(searchAgents),searchAgents=30;end
if nargin<4 || isempty(maxIterations),maxIterations=150;end
validateattributes(nRuns,{'numeric'},{'scalar','integer','>=',1});
validateattributes(searchAgents,{'numeric'},{'scalar','integer','>=',4});
validateattributes(maxIterations,{'numeric'},{'scalar','integer','>=',1});
if isnumeric(mapSource)
    error('This version has no map templates 1/2/3. Run generate_pallet_environment.m, then run_palletizing.');
end
if ~(ischar(mapSource)||isstring(mapSource))
    error('mapSource must be a saved .mat map filename.');
end
mapFile=char(mapSource);
if exist(mapFile,'file')~=2
    mapFile=fullfile(baseDir,mapFile);
end
if exist(mapFile,'file')~=2
    error(['Random map does not exist: %s\n',...
        'Run the script generate_pallet_environment.m first.'],mapFile);
end
scene=pallet_engine('load',mapFile);
if isfield(scene,'mapSeed'),mapSeed=scene.mapSeed;
elseif nargin<5 || isempty(mapSeed),mapSeed=20261027;end
validateattributes(mapSeed,{'numeric'},{'scalar','integer','>=',0,'<=',2147483647});
check=pallet_engine('check',scene);

assert(check.SearchFeasible && check.VerifyFeasible,...
    'Map reference trajectory fails search or independent verification.');

cfg=struct();
cfg.SearchAgents=searchAgents;
cfg.Max_iterations=maxIterations;
cfg.nRuns=nRuns;
cfg.seedBase=20261022+1000*mod(mapSeed,1000000);
cfg.makeFigures=true;
cfg.keepFiguresOpen=true;
cfg.closePreviousSceneFigures=true;
cfg.saveMatFigures=true;
cfg.showRobotSnapshots=false;
cfg.fig4ObjectiveYMin=.60;
% Figure 04: show the verified-feasible mean on all eight bars (3 decimals).
% The drawing routine is in replot_pallet_saved.m, called below after save.
cfg.fig4BarValueLabels=true;
cfg.fig4BarValueDecimals=3;
% Figure 04: algorithm tick labels alone; no redundant X-axis title.
cfg.fig4ShowXAxisTitle=false;
% Figure 05: one horizontal, four-column legend above all joint panels.
cfg.fig5SharedLegendTop=true;
cfg.mapFile=mapFile;
cfg.mapSeed=mapSeed;
cfg.caseIds=scene.id;
cfg.runMode='random';
% Timestamp prevents accidental overwrite of earlier independent runs.
folderName=sprintf('%s_R%d_N%d_T%d_%s',scene.name,nRuns,...
    searchAgents,maxIterations,datestr(now,'yyyymmdd_HHMMSS'));
cfg.outputDir=fullfile(baseDir,'Results_RandomPallet',folderName);
if exist(cfg.outputDir,'dir')~=7,mkdir(cfg.outputDir);end
[names,optimizers,sourceInfo]=load_original_optimizers();
cfg.originalSources=sourceInfo;
assert(numel(optimizers)==8,'Expected exactly eight optimizers');
assert(searchAgents>=6 && mod(searchAgents,3)==0, ...
    'Population size must be a multiple of three and at least six for MSMLPSO.');
nAlg=numel(optimizers);
cfg.populationByAlgorithm=repmat(searchAgents,1,nAlg);
cfg.implementationMode='paper_based_comparison';
assert(scene.nOpt==scene.nReport,'Objective sampling mismatch');
if nRuns<30
    fprintf('NOTICE: %d run(s) is exploratory. Use 30+ for paper statistics.\n',nRuns);
end
fprintf('\nMAP: %s\n',mapFile);
fprintf('OBSTACLES: %d | seed=%d | buffered gap=%.4f m\n',...
    numel(scene.obstacles),scene.mapSeed,check.SearchGap_m);
metricNames={'Objective','TravelTime_s','PathLength_m','MotionEffort_rad2_s',...
 'JerkIndex','MinClearance_m','MinObstacleClearance_m','MinDividerClearance_m',...
 'MaxConstraintViolation','CollisionSamples','Feasible',...
 'MaxJointSpeedRatio','MaxJointAccelRatio','MaxJointJerkRatio',...
 'VerifyFeasible','VerifyMinClearance_m','VerifyMinObstacleClearance_m',...
 'VerifyMaxViolation'};
summaryCases=cell(1,1);
for si=1:1
 sc=scene;
 assert(sc.nOpt==sc.nReport, 'Search and reported objective MUST have same sampling');
 caseDir=cfg.outputDir;
 if ~exist(caseDir,'dir'),mkdir(caseDir);end
 % Archive the exact environment together with its experimental results.
 try
     copyfile(mapFile,fullfile(caseDir,'EnvironmentMap.mat'));
 catch err
     warning('Map copy failed (scene remains in ExperimentData.mat): %s',err.message);
 end
 % Separate map-only visualization; the five algorithm figures remain unchanged.
 try
     hMap=pallet_engine('preview',sc,fullfile(caseDir,'00_EnvironmentMap'));
     close(hMap);
 catch err
     warning('Map preview could not be exported: %s',err.message);
 end
 [refCost,refMetric]=pallet_engine('objective',sc.xNominal,sc,sc.nOpt);
 [~,refVerify]=pallet_engine('objective',sc.xNominal,sc,sc.nVerify);
 assert(refVerify.Feasible==1, 'Nominal reference path is not feasible in %s',sc.name);
 fprintf('\n===== %s | D=%d | Iter=%d | Runs=%d =====\n',...
    sc.name,sc.dim,cfg.Max_iterations,nRuns);
 fprintf('Population sizes: %s\n',mat2str(cfg.populationByAlgorithm));
 fprintf('Reference: J=%.6g | T=%.3fs | L=%.3fm | minimum obstacle gap %.3fm\n',...
    refCost,refMetric.TravelTime_s,refMetric.PathLength_m,refVerify.MinObstacleClearance_m);
 fprintf('Search/report=%d nodes/segment; independent verification=%d, physical safety gap=%.0f mm; search reserve=%.0f mm\n',...
   sc.nOpt,sc.nVerify,sc.clearanceRequired*1000,(sc.searchClearanceRequired-sc.clearanceRequired)*1000);

 scores=nan(nRuns,nAlg);runtime=nan(nRuns,nAlg);fe=zeros(nRuns,nAlg);
 metrics=nan(nRuns,nAlg,numel(metricNames));
 curves=cell(nRuns,nAlg);bestVectors=cell(nRuns,nAlg);
 for ir=1:nRuns
   sameSeed=cfg.seedBase+10000*sc.id+ir;
   for alg=1:nAlg
     rng(sameSeed,'twister');
     count=0; tStart=tic;
     [fit,xbest,curve]=optimizers{alg}(cfg.populationByAlgorithm(alg),cfg.Max_iterations,...
                  sc.lb,sc.ub,sc.dim,@countedObjective);
     runtime(ir,alg)=toc(tStart);
     fe(ir,alg)=count;
     % Actual objective-call count is logged, not used as a stopping condition.
     assert(numel(xbest)==sc.dim && numel(curve)==cfg.Max_iterations,...
        'Optimizer %s returned unexpected solution/curve size',names{alg});
     curve=curve(:)';
     assert(all(diff(curve)<=1e-7*max(1,abs(fit))) && ...
       abs(curve(end)-fit)<=1e-7*max(1,abs(fit)),...
       'Convergence trace invalid for %s', names{alg});
     % These after-search calculations are NOT counted as search FEs.
     % Reported objective is identically sampled to search objective.
     [repCost,m]=pallet_engine('objective',xbest,sc,sc.nReport);
     [~,v]=pallet_engine('objective',xbest,sc,sc.nVerify);
     if abs(repCost-fit)>max(1e-7,1e-7*abs(fit))
       error('Search/report cost mismatch: %s, case %s',names{alg},sc.name);
     end
     vals=[repCost m.TravelTime_s m.PathLength_m m.MotionEffort_rad2_s...
       m.JerkIndex m.MinClearance_m m.MinObstacleClearance_m...
       m.MinDividerClearance_m m.MaxConstraintViolation m.CollisionSamples...
       m.Feasible m.MaxJointSpeedRatio m.MaxJointAccelRatio...
       m.MaxJointJerkRatio v.Feasible v.MinClearance_m...
       v.MinObstacleClearance_m v.MaxConstraintViolation];
     metrics(ir,alg,:)=reshape(vals,1,1,[]);
     scores(ir,alg)=fit;
     bestVectors{ir,alg}=xbest(:)';curves{ir,alg}=curve;
     fprintf('%-19s | %-19s | %2d/%2d | J=%10.5g | T=%6.3f | L=%6.3f | Vfy=%d | gap=%7.3f | %.2fs\n',...
       sc.name,names{alg},ir,nRuns,fit,m.TravelTime_s,m.PathLength_m,...
       logical(v.Feasible),v.MinObstacleClearance_m,runtime(ir,alg));
   end
 end

 % Save ALL repeats and ALL verification metrics as separate columns.
 rawRows=cell(nRuns*nAlg,7+numel(metricNames));nrow=0;
 for ir=1:nRuns
  for alg=1:nAlg
   nrow=nrow+1;
   rawRows(nrow,1:7)={names{alg},ir,scores(ir,alg),runtime(ir,alg),fe(ir,alg),cfg.populationByAlgorithm(alg),cfg.seedBase+10000*sc.id+ir};
   for j=1:numel(metricNames)
     rawRows{nrow,7+j}=metrics(ir,alg,j);
   end
  end
 end
 rawNames=[{'Algorithm','Run','SearchObjective','OptimizationTime_s','SearchFE','PopulationSize','RunSeed'},metricNames];
 writetable(cell2table(rawRows,'VariableNames',rawNames),...
            fullfile(caseDir,'AllRuns_AllAlgorithms.csv'));
 writeCSV(scores,fullfile(caseDir,'SearchObjective_30Runs_or_Debug.csv'));

 selectedRun=zeros(1,nAlg);traj=cell(1,nAlg);
 for alg=1:nAlg
   % Select among INDEPENDENTLY verified feasible candidates first.
   valid=find(metrics(:,alg,15)>.5);
   if ~isempty(valid)
      [~,z]=min(scores(valid,alg)); ir=valid(z);
   else
      % Only for visualization/diagnosis; explicitly NOT a safe robot path.
      [~,ir]=min(squeeze(metrics(:,alg,18)));
      warning('%s: %s found NO dense-verified feasible path. Candidate is UNSAFE.',sc.name,names{alg});
   end
   selectedRun(alg)=ir;
   [~,~,traj{alg}]=pallet_engine('objective',bestVectors{ir,alg},sc,sc.nVerify);
   t=traj{alg};
   A=[t.time t.tcp t.q t.qd t.qdd t.qddd t.clearanceSamples];
   head=[{'time_s','x_m','y_m','z_m'},...
     arrayfun(@(k)sprintf('q%d_rad',k),1:4,'UniformOutput',false),...
     arrayfun(@(k)sprintf('qd%d_rad_s',k),1:4,'UniformOutput',false),...
     arrayfun(@(k)sprintf('qdd%d_rad_s2',k),1:4,'UniformOutput',false),...
     arrayfun(@(k)sprintf('qddd%d_rad_s3',k),1:4,'UniformOutput',false),...
     {'EnvelopeClearance_m'}];
   writetable(array2table(A,'VariableNames',head),...
       fullfile(caseDir,sprintf('RepresentativePath_A%02d.csv',alg)));
 end

 T=table();T.Algorithm=names(:);
 T.MeanObjective=mean(scores,1)';T.StdObjective=std(scores,0,1)';
 T.MeanTime_s=mean(metrics(:,:,2),1)';
 T.StdTime_s=std(metrics(:,:,2),0,1)';
 T.MeanPathLength_m=mean(metrics(:,:,3),1)';
 T.StdPathLength_m=std(metrics(:,:,3),0,1)';
 T.MeanMotionEffort=mean(metrics(:,:,4),1)';
 T.MeanJerkIndex=mean(metrics(:,:,5),1)';
 T.WorstObstacleClearance_m=min(metrics(:,:,17),[],1)';
 T.MeanObstacleClearance_m=mean(metrics(:,:,17),1)';
 T.MeanDividerClearance_m=mean(metrics(:,:,8),1)';
 T.VerifiedSuccessRate_percent=100*mean(metrics(:,:,15),1)';
 % Feasibility-first paper tables: never rank failed runs as a good trajectory.
 T.VerifiedFeasibleCount=sum(metrics(:,:,15)>.5,1)';
 T.VerifiedFeasibleMeanObjective=nan(nAlg,1);
 T.VerifiedFeasibleStdObjective=nan(nAlg,1);
 T.VerifiedFeasibleMeanTime_s=nan(nAlg,1);
 T.VerifiedFeasibleMeanPathLength_m=nan(nAlg,1);
 T.VerifiedFeasibleMeanMotionEffort=nan(nAlg,1);
 T.VerifiedFeasibleStdMotionEffort=nan(nAlg,1);
 T.VerifiedFeasibleMinObstacleClearance_m=nan(nAlg,1);
 T.VerifiedFeasibleMeanJerkIndex=nan(nAlg,1);
 for ja=1:nAlg
   ok=metrics(:,ja,15)>.5;
   if any(ok)
     a=scores(ok,ja);T.VerifiedFeasibleMeanObjective(ja)=mean(a);
     if numel(a)>1,T.VerifiedFeasibleStdObjective(ja)=std(a,0);else,T.VerifiedFeasibleStdObjective(ja)=0;end
     b=metrics(ok,ja,2);T.VerifiedFeasibleMeanTime_s(ja)=mean(b);
     c=metrics(ok,ja,3);T.VerifiedFeasibleMeanPathLength_m(ja)=mean(c);
     e=metrics(ok,ja,4);T.VerifiedFeasibleMeanMotionEffort(ja)=mean(e);
     T.VerifiedFeasibleStdMotionEffort(ja)=std(e,0);
     T.VerifiedFeasibleMinObstacleClearance_m(ja)=min(metrics(ok,ja,17));
     T.VerifiedFeasibleMeanJerkIndex(ja)=mean(metrics(ok,ja,5));
   end
 end
 T.MeanMaxViolation=mean(metrics(:,:,18),1)';
 T.MeanOptimizationTime_s=mean(runtime,1)';
 T.PopulationSize=cfg.populationByAlgorithm(:);
 T.ActualSearchEvaluationsMean=mean(fe,1)';
 T.ActualSearchEvaluationsMin=min(fe,[],1)';
 T.ActualSearchEvaluationsMax=max(fe,[],1)';
 T.SelectedRun=selectedRun(:);
 T.SelectedRunVerifiedFeasible=zeros(nAlg,1);
 for ja=1:nAlg,T.SelectedRunVerifiedFeasible(ja)=metrics(selectedRun(ja),ja,15);end
 writetable(T,fullfile(caseDir,'Summary_AllAlgorithms.csv'));
 disp(T);
 stats=pallet_statistics(scores,names);
 writetable(stats,fullfile(caseDir,'PairedStatistics.csv'));
 save(fullfile(caseDir,'ExperimentData.mat'),'sc','names','cfg','scores','runtime',...
    'fe','metrics','metricNames','curves','bestVectors','selectedRun','traj','T','stats');
 if cfg.makeFigures
   replot_pallet_saved(fullfile(caseDir,'ExperimentData.mat'));
 end
 summaryCases{si}=struct('Scenario',sc.name,'Table',T);
end
save(fullfile(cfg.outputDir,'AllScenarios.mat'),'summaryCases','cfg','names');
combined=table();
for is=1:numel(summaryCases)
 item=summaryCases{is};tmp=item.Table;
 tmp.Scenario=repmat({item.Scenario},height(tmp),1);
 tmp=tmp(:,[size(tmp,2),1:size(tmp,2)-1]);
 combined=[combined;tmp]; %#ok<AGROW>
end
writetable(combined,fullfile(cfg.outputDir,'AcrossScenarios_AllAlgorithms.csv'));
fprintf('\nCOMPLETE: randomized map %s; images and .fig files are under %s\n',...
    summaryCases{1}.Scenario,cfg.outputDir);
fprintf('Five figures: trajectory, convergence, boxplots, means, joint profiles.\n');
fprintf('Implementation mode: %s\n',cfg.implementationMode);

 if nargout>0,varargout{1}=cfg.outputDir;end

 function fx=countedObjective(x)
   count=count+1;
   fx=pallet_engine('objective',x,sc,sc.nOpt,false);
 end
end
function writeCSV(a,path)
try
 writematrix(a,path);
catch
 dlmwrite(path,a,'precision','%.16g');
end
end

% ===== Statistics (formerly pallet_statistics.m) =====
function T=pallet_statistics(scores,names)
%PALLET_STATISTICS Paired statistics for comparable minimization scores.
% Uses exact paired sign test always. Optional Wilcoxon when signrank exists.
% Also reports per-case Friedman omnibus p via chi-square approximation.
[nRuns,nA]=size(scores);
rankRows=zeros(nRuns,nA);
for r=1:nRuns,rankRows(r,:)=tiedRanks(scores(r,:));end
rankMean=mean(rankRows,1)';
rankSums=sum(rankRows,1);
Q=(12/(nRuns*nA*(nA+1)))*sum(rankSums.^2)-3*nRuns*(nA+1);
tieSum=0;
for r=1:nRuns
 [~,~,ix]=unique(rankRows(r,:));
 counts=accumarray(ix(:),1);
 tieSum=tieSum+sum(counts.^3-counts);
end
correction=1-tieSum/(nRuns*(nA^3-nA));
if correction>0,Q=max(0,Q/correction);else,Q=0;end
friedmanP=gammainc(Q/2,(nA-1)/2,'upper');
if exist('friedman','file')==2
 try
  friedmanP=friedman(scores,1,'off');
 catch
  % Keep a dependency-free asymptotic approximation.
 end
end
pWilcoxon=nan(nA,1);pSign=nan(nA,1);
for j=1:nA
 if j==2,continue;end
 delta=scores(:,2)-scores(:,j);delta=delta(delta~=0);
 n=numel(delta);
 if n>0
  m=min(sum(delta>0),sum(delta<0));
  % Exact two-sided binomial sign test; valid for arbitrary objective gaps.
  coef=1;
  p=coef;
  for kk=1:m
   coef=coef*(n-kk+1)/kk;
   p=p+coef;
  end
  pSign(j)=min(1,2*p/(2^n));
 else
  pSign(j)=1;
 end
 if exist('signrank','file')==2
  try
   pWilcoxon(j)=signrank(scores(:,2),scores(:,j));
  catch
   pWilcoxon(j)=NaN;
  end
 end
end
Algorithm=names(:);MeanRank=rankMean;
Wilcoxon_p_vs_BGSPSO=pWilcoxon;SignTest_p_vs_BGSPSO=pSign;
FriedmanOmnibus_p=repmat(friedmanP,nA,1);
Wilcoxon_Holm_p_vs_BGSPSO=holmAdjust(pWilcoxon);
SignTest_Holm_p_vs_BGSPSO=holmAdjust(pSign);
FriedmanStatistic=repmat(Q,nA,1);
KendallW=repmat(Q/(nRuns*(nA-1)),nA,1);
T=table(Algorithm,MeanRank,Wilcoxon_p_vs_BGSPSO,Wilcoxon_Holm_p_vs_BGSPSO,...
 SignTest_p_vs_BGSPSO,SignTest_Holm_p_vs_BGSPSO,FriedmanOmnibus_p,FriedmanStatistic,KendallW);
fprintf('Friedman omnibus p = %.6g | lower mean rank is better\n',friedmanP);
end
function out=holmAdjust(p)
out=nan(size(p)); idx=find(isfinite(p));
[sorted,ord]=sort(p(idx)); m=numel(sorted); prev=0;
for k=1:m
 prev=min(1,max(prev,(m-k+1)*sorted(k)));
 out(idx(ord(k)))=prev;
end
end
function ranks=tiedRanks(x)
[s,ids]=sort(x(:)','ascend');n=numel(s);ranks=zeros(1,n);
i=1;while i<=n
 j=i;while j<n && abs(s(j+1)-s(i))<=eps(max(1,abs(s(i)))),j=j+1;end
 ranks(ids(i:j))=(i+j)/2;i=j+1;
end
end


% ===== Shared model services, local to main (not separate MATLAB files) =====
function varargout=pallet_engine(mode,varargin)
% This private utility does NOT generate the map. The map is generated
% directly by the standalone script generate_pallet_environment.m.
switch lower(char(mode))
 case 'load'
    s=load(char(varargin{1}));
    if isfield(s,'scene'),sc=s.scene;
    elseif isfield(s,'sc'),sc=s.sc;
    else,error('MAT file lacks scene/sc structure.');end
    assertScene(sc);varargout{1}=sc;
 case 'check'
    sc=varargin{1};assertScene(sc);
    [~,ms]=pallet_objective(sc.xNominal,sc,sc.nOpt,false);
    [~,mv]=pallet_objective(sc.xNominal,sc,sc.nVerify,true);
    varargout{1}=struct('SearchFeasible',logical(ms.Feasible),...
       'VerifyFeasible',logical(mv.Feasible),...
       'SearchGap_m',ms.MinObstacleClearance_m,...
       'VerifyGap_m',mv.MinObstacleClearance_m);
 case 'objective'
    [varargout{1:nargout}]=pallet_objective(varargin{:});
 case 'preview'
    if nargout>0,varargout{1}=previewMap(varargin{:});
    else,previewMap(varargin{:});end
 otherwise
    error('Unknown internal pallet engine mode: %s',char(mode));
end
end

function gap=minEnvelopeGap(tr,lo,hi,sc)
% Reuse the EXACT envelope geometry used in pallet_trajectory.
N=size(tr.tcp,1);
L=repmat(lo,N,1);H=repmat(hi,N,1);
d0=min(signedBox(tr.tcp,lo,hi)-sc.payloadRadius);
d1=min(segmentBoxDistance(tr.shoulder,tr.elbow,L,H)-sc.linkRadius);
d2=min(segmentBoxDistance(tr.elbow,tr.wrist,L,H)-sc.linkRadius);
d3=min(segmentBoxDistance(tr.wrist,tr.tcp,L,H)-sc.payloadRadius);
gap=min([d0 d1 d2 d3]);
end


function assertScene(sc)
required={'robot','obstacles','pick','place','lb','ub','dim',...
          'nominalWaypoints','xNominal','nOpt','nVerify','name'};
for k=1:numel(required)
    assert(isfield(sc,required{k}),'Map missing field %s',required{k});
end
assert(sc.dim==21 && numel(sc.lb)==21 && numel(sc.ub)==21,...
       'Only original 21D palletizing maps are supported');
end


function fig=previewMap(sc,outPath)
if nargin<2,outPath='';end
assertScene(sc);
[~,m,T]=pallet_objective(sc.xNominal,sc,sc.nVerify,true);
fig=figure('Color','w','Name',['Random map - ' sc.name],...
    'Position',[80 70 1460 720]);
font='Times New Roman';
ax1=axes('Parent',fig,'Units','normalized','Position',[.075 .18 .42 .70]);
hold(ax1,'on');box(ax1,'on');grid(ax1,'off');axis(ax1,'equal');
for k=1:numel(sc.obstacles),drawMapBox(ax1,sc.obstacles(k));end
plot3(ax1,T.tcp(:,1),T.tcp(:,2),T.tcp(:,3),'k--','LineWidth',1.8);
plot3(ax1,sc.pick(1),sc.pick(2),sc.pick(3),'kp','MarkerFaceColor',[.2 .7 .3]);
plot3(ax1,sc.place(1),sc.place(2),sc.place(3),'ks','MarkerFaceColor',[.95 .75 .1]);
xlabel(ax1,'X (m)');ylabel(ax1,'Y (m)');zlabel(ax1,'Z (m)');
title(ax1,'3D randomized obstacle environment','FontWeight','normal');
view(ax1,35,25);xlim(ax1,[-.20 1.30]);ylim(ax1,[-.86 1]);zlim(ax1,[0 1.67]);
set(ax1,'FontName',font,'FontSize',11,'XTick',linspace(-.2,1.3,6),...
    'YTick',linspace(-.8,1,5),'ZTick',linspace(0,1.6,5));
ax2=axes('Parent',fig,'Units','normalized','Position',[.555 .18 .42 .70]);
hold(ax2,'on');box(ax2,'on');grid(ax2,'off');axis(ax2,'equal');
for k=1:numel(sc.obstacles)
    b=sc.obstacles(k);a=b.lo;z=b.hi;
    patch(ax2,[a(1) z(1) z(1) a(1)],[a(2) a(2) z(2) z(2)],b.rgb,...
        'FaceAlpha',.14,'EdgeColor',b.rgb,'LineWidth',.9);
    label=b.name;
    if ~isempty(strfind(label,'RandomPost')),label='Post';end %#ok<STREMP>
    if ~isempty(strfind(label,'RandomShelf')),label='Shelf';end %#ok<STREMP>
    if ~isempty(strfind(label,'RandomBeam')),label='Beam';end %#ok<STREMP>
    c=(a+z)/2;rot=30;if mod(k,2)==0,rot=-30;end
    text(ax2,c(1),c(2),label,'Rotation',rot,'FontName',font,...
        'FontSize',7.4,'BackgroundColor','none',...
        'HorizontalAlignment','center','Interpreter','none','Clipping','on');
end
plot(ax2,T.tcp(:,1),T.tcp(:,2),'k--','LineWidth',1.8);
plot(ax2,sc.pick(1),sc.pick(2),'kp','MarkerFaceColor',[.2 .7 .3]);
plot(ax2,sc.place(1),sc.place(2),'ks','MarkerFaceColor',[.95 .75 .1]);
xlabel(ax2,'X (m)');ylabel(ax2,'Y (m)');
title(ax2,'XY top view with inclined obstacle labels','FontWeight','normal');
xlim(ax2,[-.20 1.30]);ylim(ax2,[-.86 1]);
set(ax2,'FontName',font,'FontSize',11,'XTick',linspace(-.2,1.3,6),...
    'YTick',linspace(-.8,1,5));
annotation(fig,'textbox',[.06 .025 .88 .035],'EdgeColor','none',...
    'HorizontalAlignment','center','FontName',font,'FontSize',9,...
    'String',sprintf('%s | %d boxes | nominal dense check: %d | minimum gap %.3f m',...
        sc.name,numel(sc.obstacles),m.Feasible,m.MinObstacleClearance_m));
annotation(fig,'textbox',[.040 .88 .04 .05],'String','(a)',...
    'EdgeColor','none','FontName',font,'FontSize',14);
annotation(fig,'textbox',[.52 .88 .04 .05],'String','(b)',...
    'EdgeColor','none','FontName',font,'FontSize',14);
if ~isempty(outPath)
    [folder,~,~]=fileparts(outPath);
    if ~isempty(folder) && exist(folder,'dir')~=7,mkdir(folder);end
    print(fig,[outPath '.png'],'-dpng','-r600');
    savefig(fig,[outPath '.fig']);
end
end

function drawMapBox(ax,b)
a=b.lo;z=b.hi;
V=[a(1) a(2) a(3);z(1) a(2) a(3);z(1) z(2) a(3);a(1) z(2) a(3);...
   a(1) a(2) z(3);z(1) a(2) z(3);z(1) z(2) z(3);a(1) z(2) z(3)];
F=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
patch(ax,'Faces',F,'Vertices',V,'FaceColor',b.rgb,'FaceAlpha',.20,...
      'EdgeColor',b.rgb,'LineWidth',.7);
end


function [cost,m,tr]=pallet_objective(x,scene,nSample,validationMode)
%PALLET_OBJECTIVE COMMON constrained 21D minimization model for all 8 methods.
% Search/report: 61 nodes/segment and a 10-mm obstacle safety buffer.
% Verification: 181 nodes/segment and original 20-mm physical clearance.
% Feasible-first score guarantees any feasible solution dominates infeasible.
% IMPORTANT: post-search verification evaluations do NOT enter search FE.
if nargin<3 || isempty(nSample),nSample=scene.nOpt;end
if nargin<4 || isempty(validationMode)
 validationMode=(nSample==scene.nVerify);
end
tr=pallet_trajectory(x,scene,nSample,validationMode);
metric=[tr.totalTime tr.pathLength tr.motionEffort tr.jerkIndex];
base=sum(scene.weight.*(metric./scene.scale));
% Weak soft preference for >45 mm gap, avoids grazing obstacle walls.
softGap=8*max(0,.045-tr.minObstacleClearance).^2;
v=max(0,tr.violationVector);
% STRICT feasibility-first rank (not squared penalties close to zero).
% A hard gate + increasing smooth severity drives infeasible candidates
% toward feasibility. Feasible solutions are ranked by their true cost.
normalized=v./scene.violationScale;
if ~tr.feasible
 cost=base+softGap+scene.infeasibleGate+scene.constraintPenalty*sum(normalized);
else
 cost=base+softGap;
end
if ~isfinite(cost),cost=1e15;end
if nargout>1
 m=struct('Objective',cost,'TravelTime_s',tr.totalTime,...
 'PathLength_m',tr.pathLength,'MotionEffort_rad2_s',tr.motionEffort,...
 'JerkIndex',tr.jerkIndex,'MinClearance_m',tr.minClearance,...
 'MinObstacleClearance_m',tr.minObstacleClearance,...
 'MaxJointSpeedRatio',tr.velRatio,'MaxJointAccelRatio',tr.accRatio,...
 'MaxJointJerkRatio',tr.jerkRatio,'MaxConstraintViolation',tr.maxConstraintViolation,...
 'CollisionSamples',tr.collisionCount,'Feasible',double(tr.feasible),...
 'MinDividerClearance_m',tr.minDividerClearance,...
 'WaypointX',reshape(tr.waypoints',1,[]));
end
end

% ===== Original trajectory and exact envelope collision check (unchanged) =====
function tr=pallet_trajectory(x,sc,nSegment,validationMode)
%PALLET_TRAJECTORY 7th-degree piecewise Cartesian polynomial, C3 at knots.
% Task: pickup -> five movable internal nodes -> placement. Joint trajectories
% are obtained via analytical 4R elbow-down inverse kinematics.
% This is a TRAJECTORY model with timestamps, NOT a grid A* map.
if nargin<3,nSegment=sc.nOpt;end
if nargin<4,validationMode=false;end
% Search and independent validation use different SAFETY THRESHOLDS, not different physics.
if validationMode
 requiredClearance=sc.clearanceRequired;
 angleBuffer=0;speedFactor=1;accelFactor=1;jerkFactor=1;
else
 requiredClearance=sc.searchClearanceRequired;
 angleBuffer=sc.searchJointLimitBuffer;
 speedFactor=sc.searchSpeedFactor;accelFactor=sc.searchAccelFactor;
 jerkFactor=sc.searchJerkFactor;
end
x=x(:)'; assert(numel(x)==sc.dim,'Decision vector length mismatches scene.dim');
W=sc.nominalWaypoints;
K=size(W,1);nFree=K-2;
W(2:K-1,:)=W(2:K-1,:)+reshape(x(1:3*nFree),3,nFree)';
D=x(3*nFree+1:end);D=max(D,1e-3);
assert(numel(D)==K-1,'Number of durations must match segments');
V=zeros(K,3);
for j=2:K-1
    V(j,:)=.64*(W(j+1,:)-W(j-1,:))/(D(j-1)+D(j));
end
% At pickup and placement TCP velocity/acceleration/jerk are all zero.
% At interior via points, velocities match; acceleration and jerk = 0.
A=[1 1 1 1;4 5 6 7;12 20 30 42;24 60 120 210];
n=nSegment;P=zeros((K-1)*(n-1)+1,3);t=zeros(size(P,1),1);
pos=1;
for k=1:K-1
 u=linspace(0,1,n)';
 a=zeros(8,3);a(1,:)=W(k,:);a(2,:)=V(k,:)*D(k);
 rhs=[W(k+1,:)-a(1,:)-a(2,:);V(k+1,:)*D(k)-a(2,:);zeros(2,3)];
 a(5:8,:)=A\rhs;
 U=[ones(n,1),u,u.^2,u.^3,u.^4,u.^5,u.^6,u.^7];
 p=U*a;
 tt=sum(D(1:k-1))+u*D(k);
 if k>1,p=p(2:end,:);tt=tt(2:end);end
 ix=pos:(pos+numel(tt)-1);P(ix,:)=p;t(ix)=tt;pos=pos+numel(tt);
end
r=sc.robot;
yaw=atan2(P(:,2),P(:,1));rad=hypot(P(:,1),P(:,2));
z=P(:,3)+r.toolLength-r.shoulderHeight;
c3=(rad.^2+z.^2-r.L1^2-r.L2^2)/(2*r.L1*r.L2);
reachViolation=max(0,abs(c3)-1);
c3=max(-1,min(1,c3));
q3=-acos(c3);q2=atan2(z,rad)-atan2(r.L2*sin(q3),r.L1+r.L2*cos(q3));
q4=-pi/2-q2-q3;
Q=[yaw q2 q3 q4];
% The intended working sector avoids a yaw branch cut; numerical checks still apply.
qV=zeros(size(Q));qA=qV;qJ=qV;
for j=1:4
 qV(:,j)=gradient(Q(:,j),t);
 qA(:,j)=gradient(qV(:,j),t);
 qJ(:,j)=gradient(qA(:,j),t);
end
shoulder=repmat([0 0 r.shoulderHeight],size(P,1),1);
elbow=shoulder+[r.L1*cos(q2).*cos(yaw),r.L1*cos(q2).*sin(yaw),r.L1*sin(q2)];
wrist=elbow+[r.L2*cos(q2+q3).*cos(yaw),r.L2*cos(q2+q3).*sin(yaw),r.L2*sin(q2+q3)];
% Three arm segments: shoulder--elbow, elbow--wrist, wrist--TCP.
% All four arrays are N x 3 and the endpoint indexing uses links{ell+1}.
links={shoulder,elbow,wrist,P};
% Minimum CLEARANCE measured from sampled arm-link / payload envelopes.
% If negative: penetration; if 0..required: safety margin violated.
N=size(P,1);nObs=numel(sc.obstacles);
clearance=inf(N,1);perObstacle=inf(N,nObs);
% Vectorized ALL segment-box distances in ONE convex-distance bisection.
% This is much faster in MATLAB than a nested loop with 20 iterations for
% each obstacle and link, while giving precisely the same result.
Aall=zeros(N*3*nObs,3);Ball=Aall;Loall=Aall;Hiall=Aall;
radii=zeros(N*3*nObs,1);
idx=0;
for a=1:nObs
 o=sc.obstacles(a);
 for ell=1:3
   rows=idx*N+(1:N);idx=idx+1;
   Aall(rows,:)=links{ell};Ball(rows,:)=links{ell+1};
   Loall(rows,:)=repmat(o.lo,N,1);
   Hiall(rows,:)=repmat(o.hi,N,1);
   if ell==3,radii(rows)=sc.payloadRadius;
   else,radii(rows)=sc.linkRadius;end
 end
end
linkD=segmentBoxDistance(Aall,Ball,Loall,Hiall)-radii;
linkD=reshape(linkD,N,3,nObs);
perObstacle=reshape(min(linkD,[],2),N,nObs);
for a=1:nObs
 o=sc.obstacles(a);
 % End-effector/payload envelope at the TCP, checked separately.
 perObstacle(:,a)=min(perObstacle(:,a),...
      signedBox(P,o.lo,o.hi)-sc.payloadRadius);
 clearance=min(clearance,perObstacle(:,a));
end
tr.minObstacleClearance=min(clearance);
% Signed distance to floor from TCP; exclude the robot base anchored to ground.
clearance=min(clearance,P(:,3)-sc.payloadRadius);
qLo=max(repmat(r.jointLower+angleBuffer,N,1)-Q,0);
qHi=max(Q-repmat(r.jointUpper-angleBuffer,N,1),0);
angleViolation=max([qLo(:);qHi(:)]);
velRatio=max(max(abs(qV)./repmat(r.velLimit,N,1)));
accRatio=max(max(abs(qA)./repmat(r.accLimit,N,1)));
jerkRatio=max(max(abs(qJ)./repmat(r.jerkLimit,N,1)));
% Avoid R2018a compatibility issue for max(...,'all') in downstream use.
viol=[max(reachViolation),angleViolation,max(0,velRatio-speedFactor),...
 max(0,accRatio-accelFactor),max(0,jerkRatio-jerkFactor),...
 max(0,requiredClearance-min(clearance))];
tr.time=t;tr.tcp=P;tr.waypoints=W;tr.durations=D;
tr.q=Q;tr.qd=qV;tr.qdd=qA;tr.qddd=qJ;
tr.shoulder=shoulder;tr.elbow=elbow;tr.wrist=wrist;
tr.clearanceSamples=clearance;tr.minClearance=min(clearance);
tr.minDividerClearance=NaN;
for a=1:numel(sc.obstacles)
 if ~isempty(regexpi(sc.obstacles(a).name,'divider','once'))
  tr.minDividerClearance=min(perObstacle(:,a));break;
 end
end
tr.angleViolation=angleViolation;tr.reachViolation=max(reachViolation);
tr.velRatio=velRatio;tr.accRatio=accRatio;tr.jerkRatio=jerkRatio;
tr.maxConstraintViolation=max(viol);
tr.feasible=all(viol<=1e-8);tr.violationVector=viol;
tr.totalTime=sum(D);
tr.pathLength=sum(sqrt(sum(diff(P,1,1).^2,2)));
% Units: rad^2/s, a velocity-squared 'motion effort' PROXY, not electric J.
tr.motionEffort=trapz(t,sum(qV.^2,2));
% Integral normalized squared joint jerk; dimensionless after / totalTime.
tr.jerkIndex=trapz(t,sum((qJ./repmat(r.jerkLimit,N,1)).^2,2))/sum(D);
tr.maxAbsJerk=max(abs(qJ(:)));
tr.jointTravel=sum(sum(abs(diff(Q,1,1)),2));
tr.minTCPHeight=min(P(:,3));
tr.collisionCount=sum(clearance < 0);
tr.clearanceDeficit=max(0,requiredClearance-min(clearance));
tr.requiredClearance=requiredClearance;
tr.validationMode=validationMode;
end
function d=signedBox(P,lo,hi)
% Exact 3D point-to-axis-aligned-box signed distance (meters).
c=(lo+hi)*.5;h=(hi-lo)*.5;
q=abs(bsxfun(@minus,P,c))-h;
out=max(q,0);
d=sqrt(sum(out.^2,2))+min(max(q,[],2),0);
end

function d=segmentBoxDistance(A,B,lo,hi)
%SEGMENTBOXDISTANCE Globally minimize Euclidean distance segment [A,B] to box.
% Squared point-box distance along t in [0,1] is convex, and its derivative
% is monotone. Vectorized bisection resolves the closest point on each link.
% Unlike fixed spatial points, this catches narrow obstacle/link collisions.
N=size(A,1);direction=B-A;
tLo=zeros(N,1);tHi=ones(N,1);
for it=1:20
 tMid=.5*(tLo+tHi);
 P=A+bsxfun(@times,direction,tMid);
 projected=bsxfun(@min,bsxfun(@max,P,lo),hi);
 deriv=sum((P-projected).*direction,2);
 increase=(deriv<0);  % optimum is to the RIGHT when negative
 tLo(increase)=tMid(increase);
 tHi(~increase)=tMid(~increase);
end
t=.5*(tLo+tHi);
P=A+bsxfun(@times,direction,t);
projected=bsxfun(@min,bsxfun(@max,P,lo),hi);
d=sqrt(sum((P-projected).^2,2));
end
