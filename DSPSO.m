function [best_fitness,best_solution,Convergence_curve]=DSPSO(N,T,lb,ub,D,fobj)
% Dimension selection PSO. Shami et al., Cluster Computing (2025),
% DOI: 10.1007/s10586-025-05201-7, Section 3, Algorithms 1 and 2.
% Independent implementation using a fixed outer-iteration interface.
[lo,hi,X,pf,best_fitness,best_solution,Convergence_curve]=optimizer_setup(N,T,lb,ub,D,fobj);
P=X; V=(2*rand(N,D)-1).*(hi-lo)*.2; vmax=.2*(hi-lo);
M=3; TB=min(10,D); pc=.8; pm=1/D;
for t=1:T
    w=.9-.5*t/T;
    for i=1:N
        V(i,:)=w*V(i,:)+2*rand(1,D).*(P(i,:)-X(i,:))+2*rand(1,D).*(best_solution-X(i,:));
        V(i,:)=min(max(V(i,:),-vmax),vmax);
        X(i,:)=min(max(X(i,:)+V(i,:),lo),hi);
        f=optimizer_value(fobj,X(i,:));
        if f<pf(i), pf(i)=f; P(i,:)=X(i,:); end
        if f<best_fitness
            previous=best_solution; best_solution=X(i,:); best_fitness=f;
            [best_fitness,best_solution]=selectDimensions(previous,best_solution,best_fitness,M,TB,pc,pm,fobj);
        end
    end
    Convergence_curve(t)=best_fitness;
end
end
function [best,g]=selectDimensions(old,new,best,M,TB,pc,pm,obj)
% Binary genetic search over the two global-best vectors (Eq. 6).
D=numel(old); B=rand(M,D)<.5; B(1,:)=true; g=new;
for t=1:TB
    fit=zeros(M,1);
    for j=1:M
        x=old; x(B(j,:))=new(B(j,:)); fit(j)=optimizer_value(obj,x);
        if fit(j)<best, best=fit(j);g=x; end
    end
    if t==TB,break;end
    [~,ord]=sort(fit); C=false(M,D);C(1,:)=B(ord(1),:);
    for j=2:M
        a=tournament(fit);b=tournament(fit); child=B(a,:);
        if D>1 && rand<pc
            cut=randi(D-1);child(cut+1:end)=B(b,cut+1:end);
        end
        child=xor(child,rand(1,D)<pm);C(j,:)=child;
    end
    B=C;
end
end
function a=tournament(f)
ids=randi(numel(f),1,2);[~,k]=min(f(ids));a=ids(k);
end
