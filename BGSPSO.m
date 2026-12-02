function [best_fitness,best_solution,Convergence_curve] = BGSPSO(N,Max_iteration,lb,ub,dim,fobj)
% Balance-guided search particle swarm optimization for bounded minimization.
% Rank-guided competition, elite differential learning, directional memory,
% adaptive operator selection, and stagnation-triggered population rejuvenation.
% Inputs: population size, maximum iterations, bounds, dimension, objective.
% Outputs: best fitness, best position, best-so-far history.

validateattributes(N,{'numeric'},{'scalar','integer','>=',4});
validateattributes(Max_iteration,{'numeric'},{'scalar','integer','>=',1});
validateattributes(dim,{'numeric'},{'scalar','integer','>=',1});
assert(isa(fobj,'function_handle'),'fobj must be a function handle');
lb=lb(:)'; ub=ub(:)';
if isscalar(lb),lb=repmat(lb,1,dim);end
if isscalar(ub),ub=repmat(ub,1,dim);end
assert(numel(lb)==dim && numel(ub)==dim && ...
    all(isfinite(lb)) && all(isfinite(ub)) && all(ub>lb),...
    'lb,ub must be finite vectors with ub>lb');
span=ub-lb;
Vmax=.20*span;
% Population size N is set explicitly by the caller.
% ------------------ 1. Initial population ------------------
X=lb+rand(N,dim).*span;
V=(2*rand(N,dim)-1).*(.12*span);
pbest=X;
pval=zeros(N,1);
for i=1:N
    pval(i)=evalSafe(fobj,X(i,:));
end
[best_fitness,besti]=min(pval);
best_solution=pbest(besti,:);
Convergence_curve=zeros(1,Max_iteration);

% ------------------ 2. Memory and operator state ------------
prior=[.48 .37 .15]; % competitive / difference / directional
prob=prior;
trials=zeros(1,3);
wins=zeros(1,3);
muF=.53; muCR=.90;
successF=[];successCR=[];successW=[];
trend=zeros(1,dim);           % exponentially smoothed SUCCESS movement
lastStep=zeros(1,dim);
stall=0;
stallLimit=max(12,round(.10*Max_iteration));
% V5: local adaptation active only after actual lack of progress.
directedProb=.60;
directedTrials=zeros(1,2);  % directed / original, triggered only
directedWins=zeros(1,2);

% ------------------ 3. Optimization ------------------------
for t=1:Max_iteration
    tau=t/Max_iteration;
    lastBest=best_fitness;
    [~,rankID]=sort(pval,'ascend');
    eliteN=max(2,ceil((.25-.10*tau)*N));
    eliteIDs=rankID(1:eliteN);
    spread=max(std(pbest,0,1),1e-12*span);

    % Only a subset of weak agents is replaced on confirmed stagnation.
    restartNow=stall>=stallLimit;
    poorMask=false(N,1);
    if restartNow
        nPoor=max(2,ceil(.15*N));
        poorMask(rankID(end-nPoor+1:end))=true;
    end

    for i=1:N
        % Select distinct index pairs with no full randperm (cheap for N=30).
        a=randi(N-1);if a>=i,a=a+1;end
        b=randi(N-2);
        forbidden=sort([i a]);
        if b>=forbidden(1),b=b+1;end
        if b>=forbidden(2),b=b+1;end
        elite=eliteIDs(randi(eliteN));
        F=nan;CR=nan; dmode=0;

        if poorMask(i)
            op=0; % not included in operator success statistics
            if rand<.8
                % Multibasin relocation: centre is one of the good memories.
                centre=pbest(eliteIDs(randi(eliteN)),:);
                trial=centre+(2*rand-1)*.85*(pbest(a,:)-pbest(b,:));
            else
                trial=lb+rand(1,dim).*span;
            end
            V(i,:)=zeros(1,dim);
        else
            z=rand;
            if z<prob(1)
                op=1;
            elseif z<prob(1)+prob(2)
                op=2;
            else
                op=3;
            end
            trials(op)=trials(op)+1;

            switch op
                case 1  % ---------------------------------- competition
                    % Later PSO motion uses best leader more often. A small
                    % peer-difference term preserves full-dimensional diversity.
                    if rand<.20+.65*tau
                        leader=best_solution;
                    else
                        leader=pbest(elite,:);
                    end
                    w=.82-.42*tau;
                    v=w*V(i,:)...
                      +1.40*rand(1,dim).*(pbest(i,:)-X(i,:))...
                      +1.75*rand(1,dim).*(leader-X(i,:))...
                      +.11*(1-.60*tau)*rand(1,dim).*(pbest(a,:)-pbest(b,:));
                    V(i,:)=max(min(v,Vmax),-Vmax);
                    trial=X(i,:)+V(i,:);

                case 2  % -------------------------- elite differential
                    % Keep V3's reliable pbest-base mutation and success
                    % history, but use a bounded F and a forced crossover.
                    F=min(1,max(.10,muF+.12*tan(pi*(rand-.5))));
                    CR=min(1,max(0,muCR+.12*randn));
                    e=eliteIDs(randi(eliteN));
                    donor=pbest(i,:)+F*(pbest(e,:)-pbest(i,:)) ...
                          +F*(pbest(a,:)-pbest(b,:));
                    changed=rand(1,dim)<CR;
                    changed(randi(dim))=true;
                    trial=X(i,:);
                    trial(changed)=donor(changed);
                    V(i,:)=max(min(trial-X(i,:),Vmax),-Vmax);

                otherwise % ------------- elite-direction memory search
                    % New mechanism: directional drift from *successful*
                    % global-best movements, mixed with elite differential.
                    % Non-best elite centres are more likely during a stall,
                    % making this search less dependent on a single basin.
                    useOtherCentre=(stall>=floor(stallLimit/2)) || ...
                        (rand < .36*(1-tau));
                    if useOtherCentre
                        centre=pbest(eliteIDs(randi(eliteN)),:);
                    else
                        centre=best_solution;
                    end
                    direction=(pbest(a,:)-pbest(b,:));
                    scale=.60*(1-tau)+.12;
                    noise=(.15*(1-tau)+.006)*spread ...
                         +(.002*(1-tau)^2+1e-7)*span;
                    % Event-triggered asymmetric competition: evaluate ONE
                    % trial only, under the same FE budget as V4.  A directed
                    % step uses a better-minus-worse peer difference, while
                    % retaining nonzero noise to avoid collapsing diversity.
                    if stall>=max(1,floor(stallLimit/2))
                        dmode=2; % original differential while triggered
                        if rand<directedProb
                            dmode=1; % fitness-ordered differential
                            if pval(a)<=pval(b)
                                good=a; bad=b;
                            else
                                good=b; bad=a;
                            end
                            direction=pbest(good,:)-pbest(bad,:);
                            if rand<.65
                                centre=pbest(elite,:);
                            else
                                centre=best_solution;
                            end
                            scale=(.45+.20*(1-tau)) * ...
                                  (1+min(.50,stall/max(1,stallLimit)));
                            noise=(.24*(1-tau)+.020)*spread;
                        end
                        directedTrials(dmode)=directedTrials(dmode)+1;
                    end
                    trial=centre+scale*direction ...
                         +(.45+.25*tau)*trend+noise.*randn(1,dim);
                    V(i,:)=max(min(trial-X(i,:),Vmax),-Vmax);
            end
        end

        % EXACTLY ONE fobj evaluation per particle.
        trial=reflectBounds(trial,lb,span);
        f=evalSafe(fobj,trial);
        X(i,:)=trial;

        if f<pval(i)
            gain=(pval(i)-f)/max(1,abs(pval(i)));
            pbest(i,:)=trial;
            pval(i)=f;
            if op>0
                wins(op)=wins(op)+1;
                if op==3 && dmode>0
                    directedWins(dmode)=directedWins(dmode)+1;
                end
                if op==2
                    successF(end+1)=F; %#ok<AGROW>
                    successCR(end+1)=CR; %#ok<AGROW>
                    successW(end+1)=max(gain,1e-12); %#ok<AGROW>
                end
            end
        end
        if f<best_fitness
            lastStep=trial-best_solution;
            best_fitness=f;
            best_solution=trial;
            trend=.72*trend+.28*lastStep;
        end
    end

    % Operator rewards: smooth adjustment instead of overreacting to noise.
    if mod(t,5)==0
        rate=(wins+.4)./(trials+.8);
        target=rate./sum(rate);
        blend=.45*prior+.55*target;
        prob=.60*prob+.40*blend;
        prob=max(prob,.08);prob=prob/sum(prob);
        wins(:)=0;trials(:)=0;
        if sum(directedTrials)>0
            % Probability smoothed from actual personal-best success rates.
            directionalRate=(directedWins+.5)./(directedTrials+1);
            target=directionalRate(1)/sum(directionalRate);
            directedProb=.75*directedProb+.25*target;
            directedProb=max(.20,min(.80,directedProb));
        end
        directedTrials(:)=0; directedWins(:)=0;
        if ~isempty(successF)
            weight=successW/sum(successW);
            den=sum(weight.*successF);
            if den>0
                aimF=sum(weight.*successF.^2)/den;
                muF=.80*muF+.20*aimF;
            end
            muCR=.80*muCR+.20*sum(weight.*successCR);
            successF=[];successCR=[];successW=[];
        end
    end

    % Prevent a stale search direction from contaminating the next basin.
    trend=.95*trend;
    if lastBest-best_fitness>1e-12*max(1,abs(lastBest))
        stall=0;
    else
        stall=stall+1;
    end
    if restartNow
        stall=0;
        trend(:)=0;
    end
    Convergence_curve(t)=best_fitness;
end
end

function trial=reflectBounds(trial,lb,span)
z=mod(trial-lb,2*span);
trial=lb+min(z,2*span-z);
end

function f=evalSafe(fobj,x)
f=fobj(x);
assert(isnumeric(f) && isscalar(f) && isreal(f),...
    'Objective must output a real scalar.');
if ~isfinite(f),f=realmax('double')/1e100;end
end
