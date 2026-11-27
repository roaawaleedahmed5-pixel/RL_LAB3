%% Task 3 - Is the learned policy symmetric? ID 2300124
clear; clc; close all;
% Repository layout: shared inputs on path; outputs in this task's results folder.
taskDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(taskDir);
addpath(fullfile(repoDir,'ta_files'),fullfile(repoDir,'shared'));
cd(fullfile(taskDir,'results'));

resume = true;
seed = 124;
load('robotmodel.mat','agent','env');
load_system('whrobot');
mws = get_param('whrobot','ModelWorkspace');
D = getVariable(mws,'D'); L = getVariable(mws,'L');
set_param('whrobot/visualization','Commented','on');
env.UseFastRestart = 'on';
opts = rlSimulationOptions('MaxSteps',120);

%% 1. Query actor on a grid and its mirror (no simulations)
% Use collision-free handover region, all headings, several speeds/spins.
[X,Y,TH,V,W] = ndgrid(-4.5:0.5:-2.5,2.7:0.3:3.3, ...
    deg2rad(-180:15:165),[0 0.25 0.5],[-0.2 0 0.2]);
O = [X(:)';Y(:)';sin(TH(:)');cos(TH(:)');V(:)';W(:)'];
obsSign = [-1;1;1;-1;1;-1];
actSign = [1;-1];
actor = getActor(agent);
A = getAction(actor,{reshape(O,6,1,[])});
B = getAction(actor,{reshape(obsSign.*O,6,1,[])});
A = reshape(A{1},2,[]); B = reshape(B{1},2,[]);
E = abs(B-actSign.*A);
Evec = vecnorm(B-actSign.*A,2,1);
Action = ["Forward force";"Turning torque";"Combined L2 error"];
MeanError = [mean(E,2);mean(Evec)];
MaxError = [max(E,[],2);max(Evec)];
ActorSummary = table(Action,MeanError,MaxError);
fprintf('Actor grid: %d mirrored pairs\n',size(O,2));
disp(ActorSummary);
writetable(ActorSummary,'Task3_ActorSummary.csv');
save('Task3_ActorResults.mat','O','A','B','E','Evec','ActorSummary');
figure('Name','Actor symmetry error','Color','w');
bar([MeanError(1:2),MaxError(1:2)]); xticklabels(Action(1:2));
ylabel('Absolute normalized action error'); legend('Mean','Maximum'); grid on;
title('Actor mirror symmetry error');
exportgraphics(gcf,'Task3_ActorErrors.png','Resolution',200);

%% 2. Generate 24 random left starts using TA distributions
rng(seed); N = 24;
Left = zeros(N,5);
for k = 1:N
    Left(k,:) = [-(2.5+2*rand),2.7+0.6*rand, ...
        pi*(2*rand-1),0.5*rand,0.4*rand-0.2];
end
% State here is [x y theta v omega], not the six-element observation.
Right = Left;
Right(:,1) = -Left(:,1);
Right(:,3) = atan2(sin(pi-Left(:,3)),cos(pi-Left(:,3)));
Right(:,5) = -Left(:,5);
Starts = cat(3,Left,Right);
Paths = cell(N,2); Outcome = strings(N,2); Times = nan(N,2);
checkpoint = 'Task3_Checkpoint.mat';
if resume && isfile(checkpoint)
    old = load(checkpoint);
    assert(isequal(old.Starts,Starts),'Checkpoint starts differ. Set resume=false.');
    Paths = old.Paths; Outcome = old.Outcome; Times = old.Times;
end

%% 3. Simulate each pair, checkpoint after every run
for k = 1:N
    for side = 1:2
        if strlength(Outcome(k,side))>0, continue; end
        q = Starts(k,:,side);
        env.ResetFcn = @(in) resetToState(in,q(1),q(2),q(3),q(4),q(5));
        ep = sim(agent,env,opts);
        Paths{k,side} = reshape(ep.Observation.obs1.Data,6,[]);
        Outcome(k,side) = classifyEpisode(ep);
        if Outcome(k,side)=="success"
            Times(k,side) = numel(ep.Reward.Data)*0.25;
        end
        save('Task3_checkpoint_tmp.mat','Starts','Paths','Outcome','Times');
        movefile('Task3_checkpoint_tmp.mat',checkpoint,'f');
        fprintf('%d/48 | Pair %d | Side %d | %s\n',nnz(strlength(Outcome)>0),k,side,char(Outcome(k,side)));
    end
end

%% 4. Compare times and outcomes
Pair = (1:N)';
LeftOutcome = Outcome(:,1); RightOutcome = Outcome(:,2);
LeftTime_s = Times(:,1); RightTime_s = Times(:,2);
TimeDifference_s = abs(LeftTime_s-RightTime_s);
PairResults = table(Pair,Left(:,1),Left(:,2),rad2deg(Left(:,3)), ...
    LeftOutcome,RightOutcome,LeftTime_s,RightTime_s,TimeDifference_s, ...
    'VariableNames',{'Pair','LeftX','Y','LeftHeading_deg','LeftOutcome', ...
    'RightOutcome','LeftTime_s','RightTime_s','TimeDifference_s'});
disp(PairResults); writetable(PairResults,'Task3_PairResults.csv');
Side = ["Left";"Right"];
Successes = sum(Outcome=="success",1)';
Crashes = sum(Outcome=="crash",1)';
Timeouts = sum(Outcome=="timeout",1)';
MeanTime_s = mean(Times,1,'omitnan')';
Summary = table(Side,Successes,Crashes,Timeouts,MeanTime_s);
disp(Summary); writetable(Summary,'Task3_Summary.csv');
pairedOK = all(Outcome=="success",2);
fprintf('Matching outcomes: %d/%d\n',nnz(LeftOutcome==RightOutcome),N);
fprintf('Both successful: %d/%d\n',nnz(pairedOK),N);
if any(pairedOK)
    fprintf('Mean absolute time difference: %.3f s\n',mean(TimeDifference_s(pairedOK)));
    fprintf('Max absolute time difference: %.3f s\n',max(TimeDifference_s(pairedOK)));
end

%% 5. Plot all pairs together and compare times
figure('Name','All mirrored paths','Color','w','Position',[50 50 1400 900]);
tiledlayout(4,6,'TileSpacing','compact','Padding','compact');
for k = 1:N
    nexttile; drawShelves(D,L); hold on;
    a = Paths{k,1}; b = Paths{k,2};
    plot(a(1,:),a(2,:),'b-','LineWidth',1.2);
    plot(b(1,:),b(2,:),'r--','LineWidth',1.2);
    plot(a(1,1),a(2,1),'bo','MarkerFaceColor','b');
    plot(b(1,1),b(2,1),'ro','MarkerFaceColor','r');
    title(sprintf('%d: %s / %s',k,char(Outcome(k,1)),char(Outcome(k,2))),'FontSize',8);
end
sgtitle('24 mirrored pairs: blue left, red right');
exportgraphics(gcf,'Task3_AllPaths.png','Resolution',200);
figure('Name','Time comparison','Color','w');
bar(Pair,Times); xlabel('Start pair'); ylabel('Time to goal (s)');
legend('Left','Right'); grid on; title('Time to goal (failed runs omitted)');
exportgraphics(gcf,'Task3_Times.png','Resolution',200);

%% 6. Highlight an outcome mismatch or largest successful time difference
k = find(LeftOutcome~=RightOutcome,1);
if isempty(k) && any(pairedOK)
    [~,k] = max(TimeDifference_s,[],'omitnan');
elseif isempty(k)
    k = 1;
end
figure('Name','Example symmetry comparison','Color','w');
tiledlayout(1,2);
a = Paths{k,1}; b = Paths{k,2};
nexttile; drawShelves(D,L); hold on;
p1=plot(a(1,:),a(2,:),'b-','LineWidth',2);
p2=plot(b(1,:),b(2,:),'r--','LineWidth',2);
legend([p1 p2],{'Left','Right'}); title(sprintf('Pair %d: actual paths',k));
nexttile; drawShelves(D,L); hold on;
p1=plot(a(1,:),a(2,:),'b-','LineWidth',2);
p2=plot(-b(1,:),b(2,:),'r--','LineWidth',2);
legend([p1 p2],{'Left','Reflected right'}); title('Overlay after reflection');
exportgraphics(gcf,'Task3_Example.png','Resolution',200);
save('Task3_Results.mat','Starts','Paths','Outcome','Times','PairResults','Summary','ActorSummary');
env.UseFastRestart = 'off';
set_param('whrobot/visualization','Commented','off');
% Do not save changes to original model.

function in = resetToState(in, x0, y0, theta0, v0, w0)
% Start the next simulation from a given state (model-workspace variables).
in = in.setVariable('x0', x0, 'Workspace', 'whrobot');
in = in.setVariable('y0', y0, 'Workspace', 'whrobot');
in = in.setVariable('theta0', max(min(theta0, pi), -pi + 1e-6), 'Workspace', 'whrobot');  % integrator limited to +/- pi
in = in.setVariable('v0', v0, 'Workspace', 'whrobot');
in = in.setVariable('w0', w0, 'Workspace', 'whrobot');
end

function outcome = classifyEpisode(ep)
% success: terminal y below the goal line; crash: terminated anywhere else; timeout: step limit reached.
yEnd = ep.Observation.obs1.Data(2, 1, end);
if yEnd < -1.5
    outcome = "success";
elseif ep.IsDone.Data(end)
    outcome = "crash";
else
    outcome = "timeout";
end
end

function drawShelves(D, L)
% Draw the three shelves and the goal line of the warehouse model.
xl = 8;
fill([L L xl xl], [-D D D -D], [0.3 0.3 0.3], 'EdgeColor', 'none'); hold on
fill([-xl -xl -L -L], [-D D D -D], [0.3 0.3 0.3], 'EdgeColor', 'none', 'HandleVisibility', 'off')
fill([-L -L L L], [3*D xl xl 3*D], [0.3 0.3 0.3], 'EdgeColor', 'none', 'HandleVisibility', 'off')
plot([-xl xl], [-1.5 -1.5], 'g--', 'LineWidth', 1.5)
axis equal; xlim(xl * [-1 1]); ylim([-3 xl]); grid on
xlabel('x (m)'); ylabel('y (m)')
end
