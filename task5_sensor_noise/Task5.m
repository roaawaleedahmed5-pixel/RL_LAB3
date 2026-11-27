function Task5
% Task 5 - Sensor noise, ID 2300124. Run from the TA files folder.
clc; close all;
% Repository layout: shared inputs on path; outputs in this task's results folder.
taskDir = fileparts(mfilename('fullpath'));
repoDir = fileparts(taskDir);
addpath(fullfile(repoDir,'ta_files'),fullfile(repoDir,'shared'));
cd(fullfile(taskDir,'results'));

startsFile=fullfile(repoDir,'task4_model_mismatch','results','Task4_Starts.mat');
assert(isfile(startsFile),'Task4_Starts.mat is required.');
S=load(startsFile,'Starts'); Starts=S.Starts;
assert(isequal(size(Starts),[30 5]),'Expected 30 Task 4 starts.');
A=load('robotmodel.mat','agent'); agent=A.agent;
% The RL Agent block references the base workspace variable agent.
assignin('base','agent',agent);
mdl='whrobot_noise';
if bdIsLoaded(mdl), close_system(mdl,0); end
% Rebuild from the unmodified original on disk, not the open model.
copyfile(fullfile(repoDir,'ta_files','whrobot.slx'),[mdl '.slx'],'f');
load_system(mdl);
mws=get_param(mdl,'ModelWorkspace'); dt=getVariable(mws,'dt');
set_param([mdl '/visualization'],'Commented','on');
set_param([mdl '/Saturation'],'UpperLimit','1','LowerLimit','-1');
% Disconnect only the controller observation branch. Preserve reward/corners.
% Endpoint-based deletion removes only the specified branch.
delete_line(mdl,'Mux1/1','controller/1');
% Place the new blocks above the existing diagram.
add_block('simulink/Sources/Random Number',[mdl '/Position noise'], ...
    'Mean','[0 0 0 0 0 0]','Variance','[0 0 0 0 0 0]', ...
    'Seed','[124 125 126 127 128 129]','SampleTime','dt', ...
    'Position',[-120 -30 15 20]);
add_block('simulink/Math Operations/Sum',[mdl '/Noisy observation'], ...
    'Inputs','++','IconShape','rectangular','Position',[-205 65 -175 110]);
add_line(mdl,'Mux1/1','Noisy observation/1','autorouting','on');
add_line(mdl,'Position noise/1','Noisy observation/2','autorouting','on');
add_line(mdl,'Noisy observation/1','controller/1','autorouting','on');
% Log actual y from the plant (not the noisy observation).
add_block('simulink/Sinks/To Workspace',[mdl '/True y log'], ...
    'VariableName','trueY','SaveFormat','Timeseries','SampleTime','-1', ...
    'Position',[390 420 495 450]);
add_line(mdl,'robot/2','True y log/1','autorouting','on');
set_param(mdl,'ReturnWorkspaceOutputs','on');
% Check the original physical feedback paths still exist.
for name={'reward function','robot corners'}
    ph=get_param([mdl '/' name{1}],'PortHandles');
    assert(get_param(ph.Inport(1),'Line')~=-1,'True-state branch disconnected.');
end
save_system(mdl); open_system(mdl);
try, print(['-s' mdl],'-dpng','-r150','Task5_Model.png'); catch, warning('Take a screenshot of the modified model manually.'); end
env=rlSimulinkEnv(mdl,[mdl '/controller'],getObservationInfo(agent),getActionInfo(agent));
env.UseFastRestart='off'; opts=rlSimulationOptions('MaxSteps',120);
Sigma=[0;0.1;0.3;0.6;1]; N=30; C=numel(Sigma);
Outcome=strings(N,C); Times=nan(N,C); TrueY=cell(N,C); ObservedY=cell(N,C);
checkpoint='Task5_Checkpoint.mat';
if isfile(checkpoint)
    old=load(checkpoint); assert(isequal(old.Starts,Starts)&&isequal(old.Sigma,Sigma),'Checkpoint differs.');
    Outcome=old.Outcome; Times=old.Times; TrueY=old.TrueY; ObservedY=old.ObservedY;
end
for c=1:C
    % Independent x/y noise, other channels have exactly zero variance.
    set_param([mdl '/Position noise'],'Variance',mat2str([Sigma(c)^2 Sigma(c)^2 0 0 0 0]));
    for k=1:N
        if strlength(Outcome(k,c))>0, continue; end
        q=Starts(k,:);
        % Same reproducible noise sequence per starting state across levels.
        set_param([mdl '/Position noise'],'Seed',mat2str(124+10*k+(0:5)));
        env.ResetFcn=@(in) resetToState(in,q,mdl);
        ep=sim(agent,env,opts);
        info = ep.SimulationInfo(1);
        ty = info.get('trueY');
        assert(isa(ty,'timeseries'),'True y log not returned by simulation.');
        ob=ep.Observation.obs1; data=reshape(ob.Data,6,[]);
        TrueY{k,c}=[ty.Time(:),reshape(ty.Data,[],1)];
        ObservedY{k,c}=[ob.Time(:),data(2,:)'];
        if ty.Data(end)<-1.5
            Outcome(k,c)="success"; Times(k,c)=numel(ep.Reward.Data)*dt;
        elseif ep.IsDone.Data(end), Outcome(k,c)="crash";
        else, Outcome(k,c)="timeout"; end
        save('Task5_tmp.mat','Starts','Sigma','Outcome','Times','TrueY','ObservedY');
        movefile('Task5_tmp.mat',checkpoint,'f');
        fprintf('%d/%d | sigma=%.1f | start %d | %s\n',nnz(strlength(Outcome)>0),N*C,Sigma(c),k,char(Outcome(k,c)));
    end
end
Successes=sum(Outcome=="success",1)'; Crashes=sum(Outcome=="crash",1)';
Timeouts=sum(Outcome=="timeout",1)'; SuccessRate_pct=100*Successes/N;
MeanTime_s=mean(Times,1,'omitnan')';
Summary=table(Sigma,Successes,Crashes,Timeouts,SuccessRate_pct,MeanTime_s);
disp(Summary); writetable(Summary,'Task5_Summary.csv');
figure('Color','w'); tiledlayout(2,1);
nexttile; plot(Sigma,SuccessRate_pct,'o-'); ylim([0 100]); ylabel('Success (%)'); grid on;
nexttile; plot(Sigma,MeanTime_s,'o-'); xlabel('Noise standard deviation (m)'); ylabel('Mean time (s)'); grid on;
exportgraphics(gcf,'Task5_Comparison.png','Resolution',200);
% Show a successful noisy episode if available, otherwise first episode.
c=C; k=find(Outcome(:,c)=="success",1); if isempty(k), k=1; end
Y=TrueY{k,c}; Z=ObservedY{k,c};
figure('Color','w'); plot(Y(:,1),Y(:,2),'b-','LineWidth',1.5); hold on;
plot(Z(:,1),Z(:,2),'r.-'); yline(-1.5,'k--'); grid on;
xlabel('Time (s)'); ylabel('y (m)'); legend('True y','Observed y','Goal line','Location','best');
title(sprintf('Start %d, sigma=%.1f m: %s',k,Sigma(c),char(Outcome(k,c))));
exportgraphics(gcf,'Task5_TrueVsObserved.png','Resolution',200);
save('Task5_Results.mat','Starts','Sigma','Outcome','Times','TrueY','ObservedY','Summary');
summaryFile=fullfile(repoDir,'task4_model_mismatch','results','Task4_Summary.csv');
if isfile(summaryFile)
    T=readtable(summaryFile); disp(T); disp(Summary);
    fprintf('Baseline comparison: Task 4 %.2f%%, Task 5 %.2f%%\n',T.SuccessRate_pct(2),SuccessRate_pct(1));
end
end
function in=resetToState(in,q,mdl)
vars={'x0','y0','theta0','v0','w0'};
q(3)=max(min(q(3),pi),-pi+1e-6);
for j=1:5, in=in.setVariable(vars{j},q(j),'Workspace',mdl); end
end
