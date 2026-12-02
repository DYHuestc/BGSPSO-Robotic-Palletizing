function [best_fitness,best_solution,Convergence_curve]=ADMPSO(N,T,lb,ub,D,fobj)
% Adaptive Diversity-driven Multi-strategy Particle Swarm Optimization.
% L. Zhang, Applied Soft Computing 201 (2026), 115525.
% DOI: 10.1016/j.asoc.2026.115525, Section 3, Eqs. (4)-(33), Algorithm 1.
% Bounded continuous minimization; all search mechanisms are active.
validateattributes(N,{'numeric'},{'scalar','integer','>=',4});
validateattributes(T,{'numeric'},{'scalar','integer','>=',1});
validateattributes(D,{'numeric'},{'scalar','integer','>=',1});
assert(isa(fobj,'function_handle'),'Objective must be a function handle.');
lo=reshape(lb,1,[]); hi=reshape(ub,1,[]);
if isscalar(lo),lo=repmat(lo,1,D);end
if isscalar(hi),hi=repmat(hi,1,D);end
assert(numel(lo)==D && numel(hi)==D && all(isfinite(lo)) && ...
    all(isfinite(hi)) && all(hi>lo),'Invalid decision-variable bounds.');
span=hi-lo;
% Latin hypercube initialization, Eq. (4).
X=lhsPopulation(N,lo,hi); V=zeros(N,D); f=zeros(N,1);
for i=1:N,f(i)=optimizer_value(fobj,X(i,:));end
P=X; pf=f; [best_fitness,k]=min(f); best_solution=X(k,:);
initialDiv=populationDiversity(X,f); stall=0;
Convergence_curve=zeros(1,T);
for t=1:T
    tau=t/T; previousBest=best_fitness;
    % Dual-dimensional diversity and nonlinear parameter feedback, Eqs. (5)-(20).
    curDiv=populationDiversity(X,f);
    if initialDiv>eps,ratio=curDiv/initialDiv;else,ratio=1;end
    w=.2+(.95-.2)*(1-tau)^3;
    c1=.2+(2.8-.2)*(1+cos(pi*tau))/2;
    c2=.2+(2.8-.2)*(1-cos(pi*tau))/2;
    if ratio<=.3
        stFactor=1+.5*min(stall/10,3);
        w=1.2*w*stFactor; c1=1.1*c1*stFactor; c2=.9*c2;
    elseif ratio>=.7
        w=.8*w; c1=.9*c1; c2=1.1*c2;
    end
    % Fitness-ranked sampling without replacement, Eqs. (21)-(22).
    [~,order]=sort(f,'ascend'); rank=zeros(N,1); rank(order)=(1:N)';
    weights=.1+.8*(rank-1)/(N-1); % worse particles receive higher weight
    specialCount=min(N,ceil(N*.2*(1+2*(.5-min(curDiv,.5)))));
    ids=weightedSample(weights,specialCount); special=false(N,1); special(ids)=true;
    % Elite protection, Section 3.5; fixed within the iteration.
    protected=false(N,1); protected(order(1:max(1,floor(.1*N))))=true;
    elite=order(1:max(2,floor(.1*N)));
    % Keep the population and global reference fixed during candidate generation.
    X0=X; F0=f; V0=V; G=best_solution; P0=P;
    Y=X0; U=V0;
    p=.5*(1+cos(pi*tau));
    restartIDs=find(special & ~protected);
    L=lhsPopulation(numel(restartIDs),lo,hi);
    restartRow=zeros(N,1); restartRow(restartIDs)=(1:numel(restartIDs))';
    for i=1:N
        if protected(i),continue;end
        if special(i)
            % Phased special-particle strategy, Eqs. (23)-(25).
            if t<.3*T
                if rand<.4 % Algorithm 1 and Fig. 1
                    anchor=X0(i,:)+.5*(G-X0(i,:))+.3*randn(1,D);
                else
                    anchor=L(restartRow(i),:);
                end
            else
                pair=elite(randperm(numel(elite),2));
                mask=rand(1,D)<.7; anchor=X0(i,:);
                average=(X0(pair(1),:)+X0(pair(2),:))/2;
                anchor(mask)=average(mask);
                mut=rand(1,D)<.2;
                noise=.1*randn(1,D).*span;
                anchor(mut)=anchor(mut)+noise(mut);
            end
            anchor=min(max(anchor,lo),hi);
            % Standard velocity and position equations following the special move.
            U(i,:)=w*V0(i,:)+c1*rand(1,D).*(P0(i,:)-anchor) ...
                +c2*rand(1,D).*(G-anchor);
            Y(i,:)=anchor+U(i,:);
        else
            % Cosine-controlled hybrid search, Eqs. (26)-(29).
            nd=neighborhoodDirection(i,order,rank,X0,F0);
            if rand<p
                j=randi(N-1);if j>=i,j=j+1;end
                sc=.7*(X0(j,:)-X0(i,:))+.3*nd;
            else
                sc=rand*(G-X0(i,:))+nd;
            end
            U(i,:)=w*V0(i,:)+c1*rand(1,D).*(P0(i,:)-X0(i,:)) ...
                +c2*rand(1,D).*(G-X0(i,:))+p*sc;
            Y(i,:)=X0(i,:)+U(i,:);
        end
        Y(i,:)=min(max(Y(i,:),lo),hi);
    end
    % Greedy replacement of non-elite particles, Eq. (30).
    for i=1:N
        if protected(i),continue;end
        fy=optimizer_value(fobj,Y(i,:));
        if fy<f(i)
            X(i,:)=Y(i,:);V(i,:)=U(i,:);f(i)=fy;
            if fy<pf(i),P(i,:)=X(i,:);pf(i)=fy;end
        end
    end
    [value,k]=min(pf);
    if value<best_fitness,best_fitness=value;best_solution=P(k,:);end
    % Five-candidate global-best refinement, Eqs. (31)-(33), Algorithm 1.
    gamma=.05*(1-tau); center=best_solution;
    for k=1:5
        cand=min(max(center+gamma*rand(1,D),lo),hi);
        fc=optimizer_value(fobj,cand);
        if fc<best_fitness,best_fitness=fc;best_solution=cand;end
    end
    % Inject an improved global reference into the current population.
    [value,k]=min(f);
    if best_fitness<value
        X(k,:)=best_solution;P(k,:)=best_solution;
        f(k)=best_fitness;pf(k)=best_fitness;V(k,:)=0;
    end
    if best_fitness<previousBest,stall=0;else,stall=stall+1;end
    Convergence_curve(t)=best_fitness;
end
end

function X=lhsPopulation(n,lo,hi)
% Toolbox-free stratified Latin hypercube samples.
D=numel(lo);X=zeros(n,D);if n==0,return;end
for j=1:D
    X(:,j)=((randperm(n)'-1)+rand(n,1))/n;
end
X=lo+X.*(hi-lo);
end

function div=populationDiversity(X,f)
% Mean Euclidean pair distance and composite fitness spread, Eqs. (5)-(12).
N=size(X,1);s=0;mx=0;
for i=1:N-1
    d=sqrt(sum((X(i+1:N,:)-X(i,:)).^2,2));
    s=s+sum(d);mx=max(mx,max(d));
end
Ds=2*s/(N*(N-1));
if mx>0,Ds=Ds/mx;else,Ds=0;end
% Rescale before std/range to avoid overflow; equivalent for positive maxima.
scale=max(abs(f));
if scale>0
    q=f/scale;denom=max(q);
    if denom<=eps,denom=1;end
    Df=(.5*std(q,0)+.5*(max(q)-min(q)))/denom;
else
    Df=0;
end
div=.6*Ds+.4*Df;
end

function ids=weightedSample(w,k)
ids=zeros(k,1);w=w(:);
for j=1:k
    cp=cumsum(w);z=rand*cp(end);
    id=find(cp>z,1,'first');
    if isempty(id),id=find(w>0,1,'last');end
    ids(j)=id;w(id)=0;
end
end

function d=neighborhoodDirection(i,order,rank,X,f)
% Rank-nearest neighbors form up to three better/worse pairs.
% The paper leaves S and edge-neighbor selection unspecified.
N=size(X,1);D=size(X,2);S=min(3,floor((N-1)/2));
others=order(order~=i);[~,ix]=sort(abs(rank(others)-rank(i)),'ascend');
near=others(ix(1:2*S));[~,ix]=sort(rank(near));near=near(ix);
d=zeros(1,D);
for j=1:S
    a=near(j);b=near(2*S+1-j);
    if f(b)==0
        if f(a)==0,w=1;else,w=0;end
    else
        w=exp(-abs(f(a)/f(b)));
    end
    d=d+w*(X(a,:)-X(b,:));
end
d=d/S;
end
