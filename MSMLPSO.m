function [best_fitness,best_solution,Convergence_curve]=MSMLPSO(N,T,lb,ub,D,fobj)
% Multi-swarm PSO with multi-learning strategy (MPLPSO).
% Sun et al., Algorithms 19 (2026), 474, DOI:10.3390/a19060474.
% Three-particle groups, pool learning, central learning, replacement,
% and hierarchical competition (Section 3, Eqs. 3-10).
assert(mod(N,3)==0 && N>=6,'MPLPSO requires at least two groups of three particles.');
[lo,hi,X,f,best_fitness,best_solution,Convergence_curve]=optimizer_setup(N,T,lb,ub,D,fobj);
P=X;pf=f;V=(2*rand(N,D)-1).*.2.*(hi-lo);vmax=.2*(hi-lo);
groups=reshape(randperm(N),3,[])'; level=classify(groups,f); Tc=5;
for t=1:T
    w=.9-.5*t/T; A=mean(P,1); Q=P; qf=pf; G=best_solution;
    for i=1:N
        pool=find(level<=level(i));
        ids=pool(randperm(numel(pool),2)); [~,j]=min(qf(ids)); e=ids(j);
        exemplar=Q(i,:);if qf(e)<qf(i),exemplar=Q(e,:);end
        V(i,:)=w*V(i,:)+2*rand(1,D).*(exemplar-X(i,:))+2*rand(1,D).*(G-X(i,:))+2*rand(1,D).*(A-X(i,:));
        V(i,:)=min(max(V(i,:),-vmax),vmax); X(i,:)=min(max(X(i,:)+V(i,:),lo),hi);
        f(i)=optimizer_value(fobj,X(i,:));
        if f(i)<pf(i),pf(i)=f(i);P(i,:)=X(i,:);end
    end
    [v,k]=min(pf);if v<best_fitness,best_fitness=v;best_solution=P(k,:);end
    [~,worst]=max(f); r=randperm(N,2);
    x=min(max(best_solution+rand*(P(r(1),:)-P(r(2),:)),lo),hi);
    v=optimizer_value(fobj,x);
    if v<f(worst)
        X(worst,:)=x; f(worst)=v;V(worst,:)=0;
        if v<pf(worst),P(worst,:)=x;pf(worst)=v;end
    end
    if v<best_fitness,best_fitness=v;best_solution=x;end
    if mod(t,Tc)==0,level=classify(groups,f);end
    Convergence_curve(t)=best_fitness;
end
end
function level=classify(groups,f)
level=zeros(numel(f),1);
for k=1:size(groups,1)
    ids=groups(k,:);[~,ord]=sort(f(ids));level(ids(ord))=(1:3)';
end
end
