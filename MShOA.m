function [best_fitness,best_solution,Convergence_curve]=MShOA(N,T,lb,ub,D,fobj)
% Mantis Shrimp Optimization Algorithm. Sanchez Cortez et al.,
% Mathematics 13 (2025), 1500, DOI:10.3390/math13091500.
% Polarization identification and the three search strategies, Eqs. 3-15.
[lo,hi,X,~,best_fitness,best_solution,Convergence_curve]=optimizer_setup(N,T,lb,ub,D,fobj);
PTI=randi(3,N,1);
for t=1:T
    Y=X; g=best_solution;
    for i=1:N
        switch PTI(i)
            case 1
                r=randi(N-1);if r>=i,r=r+1;end
                diffusion=2*rand-1;
                Y(i,:)=g-(X(i,:)-g)+diffusion*(X(r,:)-X(i,:));
            case 2
                Y(i,:)=g*cos(pi+pi*rand);
            case 3
                k=.3*rand; if rand<.5,k=-k;end
                Y(i,:)=g+k*g;
        end
    end
    Y=min(max(Y,lo),hi);
    for i=1:N
        % Cosine of the angle between position vectors, with numerical guards.
        denom=norm(X(i,:))*norm(Y(i,:));
        if denom>0,c=dot(X(i,:),Y(i,:))/denom;else,c=0;end
        LPA=acos(min(1,max(-1,c))); RPA=pi*rand;
        [lt,ld]=polarization(LPA);[rt,rd]=polarization(RPA);
        if ld<rd,PTI(i)=lt;else,PTI(i)=rt;end
    end
    X=Y;
    for i=1:N
        f=optimizer_value(fobj,X(i,:));
        if f<best_fitness,best_fitness=f;best_solution=X(i,:);end
    end
    Convergence_curve(t)=best_fitness;
end
end
function [kind,d]=polarization(a)
refs=[0 pi/4 pi/2 3*pi/4 pi];types=[2 3 1 3 2];
[d,k]=min(abs(a-refs));kind=types(k);
end
