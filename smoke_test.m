function smoke_test()
% MATLAB-side interface test on deterministic sphere and archived reference trajectory.
[names,opts]=load_original_optimizers(true);
for k=1:numel(opts)
 rng(20261022,'twister'); N=12; T=6; D=5;
 
 lo=-5*ones(1,D); hi=5*ones(1,D); obj=@(x)sum(x(:).^2);
 [f,x,c]=opts{k}(N,T,lo,hi,D,obj);
 x=x(:)';c=c(:)';tol=1e-7*max(1,abs(f));
 assert(isscalar(f)&&isfinite(f)&&numel(x)==D&&all(isfinite(x)));
 assert(all(x>=lo-1e-10)&&all(x<=hi+1e-10),'Out of bounds: %s',names{k});
 assert(numel(c)==T&&all(isfinite(c))&&all(diff(c)<=tol));
 assert(abs(obj(x)-f)<=tol&&abs(c(end)-f)<=tol,'Best result mismatch: %s',names{k});
 fprintf('PASS: %s\n',names{k});
end
root=fileparts(mfilename('fullpath')); data=load(fullfile(root,'Maps','LatestRandomMap.mat'),'scene');
[check,~]=run_palletizing('map_reference',data.scene);
assert(check.SearchFeasible&&check.VerifyFeasible,'Archived reference is infeasible');
fprintf('PASS: archived map reference.\n');
fprintf('All %d methods and archived map reference passed.\n',numel(names));
end
