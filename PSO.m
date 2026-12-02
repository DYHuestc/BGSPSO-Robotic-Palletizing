function [best_fitness,best_solution,Convergence_curve]=PSO(N,T,lb,ub,dim,fobj)
% PSO baseline: equivalent core updates from the supplied PSO reference.
% Uses the shared six-input optimization interface.
lb=lb(:)';ub=ub(:)';if isscalar(lb),lb=repmat(lb,1,dim);end
if isscalar(ub),ub=repmat(ub,1,dim);end
span=ub-lb;vmax=.2*span;vmin=-vmax;
X=lb+rand(N,dim).*span;V=vmin+rand(N,dim).*(vmax-vmin);
pbest=X;pval=zeros(N,1);
for i=1:N,pval(i)=fobj(X(i,:));end
[best_fitness,k]=min(pval);best_solution=pbest(k,:);
Convergence_curve=zeros(1,T);
for t=1:T
 w=.9-.5*(t/T);
 for i=1:N
  V(i,:)=w*V(i,:)+1.5*rand(1,dim).*(pbest(i,:)-X(i,:))...
                      +1.5*rand(1,dim).*(best_solution-X(i,:));
  V(i,:)=max(min(V(i,:),vmax),vmin);
  X(i,:)=max(min(X(i,:)+V(i,:),ub),lb);
  f=fobj(X(i,:));
  if f<pval(i),pval(i)=f;pbest(i,:)=X(i,:);end
  if f<best_fitness,best_fitness=f;best_solution=X(i,:);end
 end
 Convergence_curve(t)=best_fitness;
end
end
