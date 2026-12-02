function [lo,hi,X,f,best,xbest,curve]=optimizer_setup(N,T,lb,ub,D,obj)
% Shared initialization for bounded minimization algorithms.
validateattributes(N,{'numeric'},{'scalar','integer','>=',4});
validateattributes(T,{'numeric'},{'scalar','integer','>=',1});
validateattributes(D,{'numeric'},{'scalar','integer','>=',1});
assert(isa(obj,'function_handle'),'Objective must be a function handle.');
lo=reshape(lb,1,[]); hi=reshape(ub,1,[]);
if isscalar(lo),lo=repmat(lo,1,D);end
if isscalar(hi),hi=repmat(hi,1,D);end
assert(numel(lo)==D && numel(hi)==D && all(isfinite(lo)) && all(isfinite(hi)) && all(hi>lo),'Invalid bounds');
X=lo+rand(N,D).*(hi-lo); f=zeros(N,1);
for i=1:N,f(i)=optimizer_value(obj,X(i,:));end
[best,k]=min(f);xbest=X(k,:);curve=zeros(1,T);
end
