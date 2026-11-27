%% Telepalpation: selected-cycle comparison (Trial 2)
% MATLAB R2020a or later; Signal Processing Toolbox (butter, filtfilt, findpeaks).
% Reads the original synchronized-time CSVs, not precomputed analysis files.
clear; close all; clc;

%% User settings
cfg.root = 'C:\0Telepalpation_control\data_sync';
cfg.run = '20261126_180951_088579';
cfg.output = fullfile(cfg.root,cfg.run,'matlab_analysis');
cfg.showRMS = false;
cfg.showImpulse = false;
cfg.showLPFRMS = true;
cfg.showLPFImpulse = false;
cfg.saveFigures = true;
cfg.evalTime = 2.0;              % seconds, common window for all four metrics
cfg.ignoreFirst = 2.0;           % seconds within each 15-s condition
cfg.modeDuration = 15;
cfg.minPeakDistance = 0.7;       % seconds
cfg.minProminence = 0.030;       % m, on X position
cfg.positionCutoff = 8;          % Hz, before differentiating
cfg.forceCutoff = 8;             % Hz, on resultant magnitude
cfg.filterOrder = 4;
cfg.mass = 0.751708;             % kg, effective sensor mass
cfg.L1 = 0.400; cfg.L2 = 0.400;  % m, assumed link lengths
cfg.M1E = -0.825322046; cfg.M2E = -2.424051670;
cfg.q1E = -0.304722562; cfg.q2E = 0.735973234;
cfg.thetaOff = 0.075099897;
cfg.normalizedSamples = 501;
cfg.stickCount = 9;              % representative outbound poses
cfg.forceXLim = [0 2.3];         % show complete selected cycles
cfg.colors = [0 0 0; 0.5 0 0.5; 0 0 1];
cfg.lightColors = [0.67 0.67 0.67; 0.83 0.64 0.87; 0.64 0.78 1];
cfg.labels = {'G','G+FF','G+FF+RFOB'};

%% Read original logs and check common clock
folder = fullfile(cfg.root,cfg.run);
T = readtable(fullfile(folder,'teensy.csv'));
L = readtable(fullfile(folder,'leptrino.csv'));
assert(all(ismember({'time_common_s','mode_id','M1_position_rad','M2_position_rad'},T.Properties.VariableNames)), 'Required Teensy columns missing.');
assert(all(ismember({'time_common_s','Fx_N_tare','Fy_N_tare'},L.Properties.VariableNames)), 'Required Leptrino columns missing.');
t = T.time_common_s; tl = L.time_common_s;
assert(all(isfinite([t;tl])) && all(diff(t)>0) && all(diff(tl)>0),'Invalid common timestamps.');
assert(all(isfinite([T.M1_position_rad; T.M2_position_rad; L.Fx_N_tare; L.Fy_N_tare])),'Nonfinite input data.');
assert(tl(1)<=t(1) && tl(end)>=t(end),'Force log does not cover Teensy clock.');
dt = median(diff(t)); fs = 1/dt;
assert(max(abs(diff(t)-dt))<0.01*dt,'Nonuniform Teensy time grid; inspect data.');
assert(all(ismember(T.mode_id,1:3)),'Unexpected mode ID.');
fprintf('Run: %s | Teensy %.6f Hz | rows %d / %d\n',cfg.run,fs,height(T),height(L));

%% Forward kinematics, then position LPF and acceleration
[x,y] = fk(T.M1_position_rad,T.M2_position_rad,cfg);
xf = zeroLPF(x,fs,cfg.positionCutoff,cfg.filterOrder);
yf = zeroLPF(y,fs,cfg.positionCutoff,cfg.filterOrder);
ax = gradient(gradient(xf,dt),dt);
ay = gradient(gradient(yf,dt),dt);

%% Sensor axes -> world axes -> inertia compensation
% World FX = sensor Fy; world FY = -sensor Fx.
% Measured inertial reaction = -m*a, so add m*a to recover external force.
FX = interp1(tl,L.Fy_N_tare,t,'linear') + cfg.mass*ax;
FY = -interp1(tl,L.Fx_N_tare,t,'linear') + cfg.mass*ay;
F = hypot(FX,FY);                 % inertia-corrected raw magnitude
F_lpf = zeroLPF(F,fs,cfg.forceCutoff,cfg.filterOrder);
% Filter complete 45-s records BEFORE extracting cycles to avoid edge artifacts.

%% Extract X minima, after 2 seconds in each condition
% G: last two consecutive cycles, use first of those (third-last to second-last minimum).
% G+FF and Full: first two consecutive cycles, use first of those (first to second minimum).
S = struct([]);
for m = 1:3
    local = t-(m-1)*cfg.modeDuration;
    idx = find(T.mode_id==m & local>=cfg.ignoreFirst);
    assert(numel(idx)>2,'Not enough data in mode %d.',m);
    [~,p] = findpeaks(-xf(idx),'MinPeakDistance',floor(cfg.minPeakDistance/dt), ...
        'MinPeakProminence',cfg.minProminence);
    p = idx(p);
    assert(numel(p)>=3,'Fewer than three X minima in mode %d.',m);
    if m==1, chosen = p(end-2:end); else, chosen = p(1:3); end
    i = chosen(1):chosen(2);
    S(m).mode = m;
    S(m).start = t(i(1)); S(m).finish = t(i(end));
    S(m).idx = i; S(m).relativeTime = t(i)-t(i(1));
    S(m).minima = local(p); S(m).selectedTwoCycles = local(chosen);
    assert(S(m).relativeTime(end)>=cfg.evalTime,'Selected cycle in mode %d is shorter than evaluation window.',m);
    fprintf('%s: minima (s) = ',cfg.labels{m}); fprintf('%.3f ',local(p)); fprintf('\n');
    fprintf('  Selected cycle %.6f to %.6f s (local), duration %.6f s\n',local(i(1)),local(i(end)),t(i(end))-t(i(1)));
end
if ~exist(cfg.output,'dir'), mkdir(cfg.output); end
selection = table(string(cfg.labels(:)),[S.start]'-(0:2)'*cfg.modeDuration, ...
    [S.finish]'-(0:2)'*cfg.modeDuration,[S.finish]'-[S.start]', ...
    'VariableNames',{'Condition','StartLocal_s','EndLocal_s','Duration_s'});
writetable(selection,fullfile(cfg.output,'selected_cycles.csv'));

%% Figure 1: inertia-corrected force, raw + 8 Hz LPF
fig = figure('Color','w','Name','Selected force waveforms','Position',[100 100 1000 550]);
axh = axes(fig); hold(axh,'on');
for m=1:3
    plot(axh,S(m).relativeTime,F(S(m).idx),'Color',cfg.lightColors(m,:), ...
        'LineWidth',0.8,'HandleVisibility','off');
end
for m=1:3
    plot(axh,S(m).relativeTime,F_lpf(S(m).idx),'Color',cfg.colors(m,:), ...
        'LineWidth',2.2,'DisplayName',cfg.labels{m});
end
xlabel(axh,'Time [s]'); ylabel(axh,'Interaction Force [N]');
xlim(axh,cfg.forceXLim); ylim(axh,[0 inf]); grid(axh,'on'); box(axh,'off');
legend(axh,'Location','best'); set(axh,'FontSize',13);
writeFigure(fig,'force_waveforms',cfg);

%% Figure 2: representative stick plot and actual end-effector paths
% Use FULL selected cycle for each path, independently of the 0-2 s metric window.
% Normalize each motor-angle trajectory to 0..1; average angles BEFORE FK.
u = linspace(0,1,cfg.normalizedSamples)';
M1 = zeros(numel(u),3); M2 = M1;
for m=1:3
    i=S(m).idx; phase=S(m).relativeTime/S(m).relativeTime(end);
    M1(:,m)=interp1(phase,T.M1_position_rad(i),u,'linear');
    M2(:,m)=interp1(phase,T.M2_position_rad(i),u,'linear');
end
[xx,yy,elx,ely] = fk(mean(M1,2),mean(M2,2),cfg);
fig = figure('Color','w','Name','Representative posture','Position',[130 130 850 650]);
axh = axes(fig); hold(axh,'on');
% Match previous figure: show first half of normalized cycle (outbound).
poseIdx=unique(round(linspace(1,1+floor((numel(u)-1)/2),cfg.stickCount)));
for j=poseIdx
    plot(axh,1000*[0 elx(j) xx(j)],1000*[0 ely(j) yy(j)], ...
        'Color',[.65 .65 .65],'LineWidth',3,'HandleVisibility','off');
    plot(axh,1000*elx(j),1000*ely(j),'o','MarkerSize',4, ...
        'MarkerFaceColor',[.5 .5 .5],'MarkerEdgeColor','none','HandleVisibility','off');
end
for m=1:3
    i=S(m).idx;
    plot(axh,1000*x(i),1000*y(i),'Color',cfg.colors(m,:), ...
        'LineWidth',2,'DisplayName',cfg.labels{m});
end
plot(axh,NaN,NaN,'Color',[.65 .65 .65],'LineWidth',3,'DisplayName','Mean posture');
plot(axh,0,0,'o','MarkerFaceColor',[.3 .3 .3],'MarkerEdgeColor','none','HandleVisibility','off');
axis(axh,'equal'); grid(axh,'on'); box(axh,'off');
xlabel(axh,'X [mm]'); ylabel(axh,'Y [mm]'); legend(axh,'Location','best'); set(axh,'FontSize',13);
writeFigure(fig,'representative_posture',cfg);

%% Figure 3 onward: enabled metrics ONLY; identical 0-2 s evaluation window
metricNames={'RMS','Impulse','LPF_RMS','LPF_Impulse'};
metricLabels={'XY force RMS [N]','Integral of XY force [N s]', ...
    'LPF Force RMS [N]','Integral of LPF XY force [N s]'};
enabled=[cfg.showRMS cfg.showImpulse cfg.showLPFRMS cfg.showLPFImpulse];
results=table(string(cfg.labels(:)),'VariableNames',{'Condition'});
gridT=linspace(0,cfg.evalTime,round(cfg.evalTime*fs)+1)';
for j=find(enabled)
    val=zeros(3,1);
    if j<=2, sig=F; else, sig=F_lpf; end
    for m=1:3
        z=interp1(t,sig,S(m).start+gridT,'linear');
        if mod(j,2)==1
            val(m)=sqrt(trapz(gridT,z.^2)/cfg.evalTime);
        else
            val(m)=trapz(gridT,z);
        end
    end
    reduction=100*(1-val/val(1));
    results.(metricNames{j})=val;
    results.([metricNames{j} '_Reduction_pct'])=reduction;
    fig=figure('Color','w','Name',metricNames{j},'Position',[160 160 620 470]);
    axh=axes(fig); b=bar(axh,1:3,val,.60,'FaceColor','flat','EdgeColor','none'); b.CData=cfg.colors;
    set(axh,'XTick',1:3,'XTickLabel',cfg.labels,'FontSize',14); ylabel(axh,metricLabels{j});
    ylim(axh,[0 max(val)*1.26]); box(axh,'off'); grid(axh,'on'); axh.XGrid='off';
    for m=1:3
        text(axh,m,val(m)+max(val)*.05,sprintf('%.3f',val(m)), ...
            'HorizontalAlignment','center','FontSize',14,'FontWeight','bold');
        if m>1
            text(axh,m,val(m)+max(val)*.18,sprintf('%.1f%%\nReduction',reduction(m)), ...
                'HorizontalAlignment','center','FontSize',14,'Color',cfg.colors(m,:));
        end
    end
    writeFigure(fig,['bar_' metricNames{j}],cfg);
end
if any(enabled), disp(results); writetable(results,fullfile(cfg.output,'force_metrics.csv')); end
fprintf('Output folder: %s\n',cfg.output);

%% Local functions
function [x,y,elx,ely] = fk(m1,m2,c)
    th1=-(m2-c.M2E)+c.q1E;
    th2=(m1-c.M1E)-c.q2E-c.thetaOff;
    elx=c.L1*cos(th1); ely=c.L1*sin(th1);
    x=elx+c.L2*cos(th2); y=ely+c.L2*sin(th2);
end
function y = zeroLPF(x,fs,fc,n)
    % SOS form avoids numerical ill-conditioning for low fc/fs ratios.
    [z,p,k]=butter(n,fc/(fs/2),'low');
    [sos,g]=zp2sos(z,p,k);
    y=filtfilt(sos,g,x);
end
function writeFigure(fig,name,c)
    if c.saveFigures
        exportgraphics(fig,fullfile(c.output,[name '.png']),'Resolution',300);
        exportgraphics(fig,fullfile(c.output,[name '.pdf']),'ContentType','vector');
        savefig(fig,fullfile(c.output,[name '.fig']));
    end
end
