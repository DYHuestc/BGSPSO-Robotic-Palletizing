function [names,optimizers,sourceInfo]=load_original_optimizers(requireAll)
% Register optimization methods using a common six-input minimization API.
if nargin<1,requireAll=true;end
root=fileparts(mfilename('fullpath'));
names={'PSO','BGSPSO','DSPSO','MDEDPSO','MSMLPSO','ADMPSO','MShOA','HLO'};
refs={'Standard PSO','Proposed BGSPSO','10.1007/s10586-025-05201-7',...
 '10.1038/s41598-024-82648-5','10.3390/a19060474','10.1016/j.asoc.2026.115525',...
 '10.3390/math13091500','10.1109/ACCESS.2026.3735902'};
optimizers=cell(1,numel(names)); keep=false(size(names));
sourceInfo=struct('name',names,'reference',refs,'source',names);
missing={};
for k=1:numel(names)
    target=fullfile(root,[names{k} '.m']);
    if exist(target,'file')~=2
        missing{end+1}=names{k}; %#ok<AGROW>
        continue
    end
    assert(strcmp(which(names{k}),target),'MATLAB path conflict for %s.',names{k});
    optimizers{k}=str2func(names{k}); keep(k)=true;
end
if requireAll && ~isempty(missing)
    error('Missing optimizer source files: %s. Install the verified implementations before running the comparison.',strjoin(missing,', '));
end
names=names(keep);optimizers=optimizers(keep);sourceInfo=sourceInfo(keep);
end
