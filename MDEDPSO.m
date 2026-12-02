function [best_fitness,best_solution,Convergence_curve]=MDEDPSO(N,T,lb,ub,D,fobj)
% MDE-DPSO, Xu et al., Scientific Reports 15 (2025), 4518.
% DOI:10.1038/s41598-024-82648-5, Eqs. 2-12 and Algorithm 1.
[lo,hi,X,f,best_fitness,best_solution,Convergence_curve]=optimizer_setup(N,T,lb,ub,D,fobj);
P=X;pf=f; V=zeros(N,D); F=.5; CR=.9; c3=.1; Nar=100; limit=10; stagnant=zeros(N,1);
archive=X; af=f;
for t=1:T
    tau=t/T; w=.4+.5*cos(pi*tau/2); a=(1-log(1+tau*(exp(1)-1)))*pi/2;
    c1=2*sin(a);c2=2*cos(a); center=mean(X,1);[~,j]=min(sum((X-center).^2,2)); C=X(j,:);
    V=w*V+c1*rand(N,D).*(P-X)+c2*rand(N,D).*(best_solution-X)+c3*rand(N,D).*(C-X)+.01*(rand(N,D)-.5);
    X=min(max(X+V,lo),hi);
    for i=1:N
        f(i)=optimizer_value(fobj,X(i,:));
        if f(i)<pf(i),pf(i)=f(i);P(i,:)=X(i,:);stagnant(i)=0;else,stagnant(i)=stagnant(i)+1;end
        if f(i)<best_fitness,best_fitness=f(i);best_solution=X(i,:);end
    end
    [~,order]=sort(f); bestID=order(1); elite=order(1:max(1,ceil(.2*N)));
    for i=1:N
        ids=setdiff(1:N,i);r=ids(randperm(numel(ids),3));
        if stagnant(i)<=limit || i==bestID
            ep=elite(randi(numel(elite))); pool=[X;archive]; valid=setdiff(1:size(pool,1),[i,r(1)]);
            r5=valid(randi(numel(valid)));
            donor=X(i,:)+F*(X(ep,:)-X(i,:))+F*(X(r(1),:)-pool(r5,:));
        else
            donor=X(r(1),:)+F*(X(r(2),:)-X(r(3),:));
        end
        mask=rand(1,D)<CR;mask(randi(D))=true; trial=X(i,:);trial(mask)=donor(mask);
        trial=min(max(trial,lo),hi);u=optimizer_value(fobj,trial);
        if u<f(i),X(i,:)=trial;f(i)=u;stagnant(i)=0;end
        if u<pf(i),pf(i)=u;P(i,:)=trial;end
        if u<best_fitness,best_fitness=u;best_solution=trial;end
        if size(archive,1)<Nar,archive(end+1,:)=trial;af(end+1,1)=u;
        else,[worst,k]=max(af);if u<worst,archive(k,:)=trial;af(k)=u;end;end
    end
    Convergence_curve(t)=best_fitness;
end
end
