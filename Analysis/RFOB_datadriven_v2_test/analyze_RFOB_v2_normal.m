%% Online LuGre-RFOB v2 Q2: Normal backdrive experiment
% Save this script in Analysis/RFOB_datadriven_v2_test and run it.
% Signal Processing Toolbox required (butter, zp2sos).
% Reproduces the offline reference processing in prepare_dataset.py.
% Raw source data are read-only. All outputs are saved beside this script.
clear; close all; clc;

%% 1. Configuration
projectRoot = 'C:\0Telepalpation_control';
experimentID = '20261205_155047_766308'; % Normal, NOT the static-focused run
sourceDir = fullfile(projectRoot, 'AK80-Leptrino_exp_sync', 'data', experimentID);
outputDir = fileparts(mfilename('fullpath'));
assert(~isempty(outputDir), 'Save the script before running.');

J_lep = 5.005655e-4;       % [kg m^2], identified Leptrino inertia
fsMotorNominal = 2000;    % [Hz]
fsLepNominal = 1200;      % [Hz]
fcAcc = 10;               % [Hz], single-pass cutoff
fcLep = 50;               % [Hz], single-pass cutoff
filterOrder = 4;
clockBlockSec = 2;
lepDelayMs = 0;           % No fitted time shift or unverified sensor delay

% Poster appearance (edit these settings as needed)
style.font = 'Arial';
style.fontSize = 15;
style.legendSize = 12;
style.lineWidth = 1.6;
style.referenceColor = [0.09 0.38 0.68];
style.estimateColor = [0.84 0.26 0.19];
style.widthCm = 20;
style.heightCm = 8;
style.showGrid = false;
style.yLim = [-2.5 2.5]; % set [] for automatic range; same scale for full and zoom
style.showLegend = true;
style.legendLocation = 'northeast';
style.hexGridSize = 60;  % number of hexagon columns
style.scatterLim = 2.5;  % symmetric limits [Nm]; [] = automatic
style.scatterAlpha = 0.08;
style.scatterMarkerSize = 10; % points squared
style.scatterPNGdpi = 600;
style.saveFIG = true;     % Editable MATLAB figure in addition to SVG
style.zoom = [14 18; 18 23; 6 11]; % dynamic, high-load, low-speed examples
style.zoomNames = {'dynamic', 'high_load', 'low_speed'};

%% 2. Load native logs and verify the experiment
motorFile = fullfile(sourceDir, 'teensy_raw.csv');
lepFile = fullfile(sourceDir, 'leptrino_raw.csv');
infoFile = fullfile(sourceDir, 'sync_info.json');
assert(isfile(motorFile) && isfile(lepFile) && isfile(infoFile), ...
    'Required raw files not found in %s', sourceDir);
M = readtable(motorFile);
L = readtable(lepFile);
info = jsondecode(fileread(infoFile));
assert(strcmp(info.rfob_model.model_id, 'v2_Q2'), 'Unexpected estimator model.');
assert(strcmp(info.rfob_model.parameter_dataset, 'train_v2'), 'Unexpected training dataset.');
assert(strcmp(info.data_integrity, 'valid'), 'Experiment marked invalid.');
requireColumns(M, {'sample_index','timestamp_us','position_rad','speed_rad_s', ...
    'tau_ext_hat_nm','velocity_hat_rad_s','ak_output_torque_estimate_nm', ...
    'tau_friction_hat_nm'});
requireColumns(L, {'sample_index','time_pc_ns','Mz_Nm_tare'});
assert(height(M) >= 100 && height(L) >= 100, 'Insufficient raw data.');
assert(all(diff(double(M.sample_index)) == 1), 'Motor sample index gaps.');
assert(all(diff(double(L.sample_index)) == 1), 'Leptrino sample index gaps.');

stamp = double(M.timestamp_us);
dt_us = diff(stamp);
assert(all(dt_us > 0 & abs(dt_us - 500) <= 10), 'Invalid motor timestamps.');
fsMotor = 1e6 / median(dt_us);
assert(abs(fsMotor / fsMotorNominal - 1) <= 0.002, 'Unexpected motor sampling rate.');
tMotor = (stamp - stamp(1)) * 1e-6;
q = double(M.position_rad);
assert(all(abs(diff(q)) <= pi), 'Possible encoder wrap or jump.');
estMotor = double(M.tau_ext_hat_nm); % Actual Teensy online output; no refiltering

%% 3. Recalculate time synchronization (pre/post affine + local clock fit)
% The acquisition JSON says sync_complete=false but contains both anchors.
% Do not use the stored nominal-slope map or the synchronized output CSV.
pre = info.sync_pre;
post = info.sync_post;
pc0 = int64(pre.representative_pc_ns);
pc1 = int64(post.representative_pc_ns);
us0 = double(pre.representative_teensy_us);
us1 = double(post.representative_teensy_us);
assert(pc1 > pc0 && us1 > us0, 'Invalid synchronization anchors.');
scale = double(pc1 - pc0) / (us1 - us0); % ns/us
assert(scale > 990 && scale < 1010, 'Implausible Teensy clock scale.');
tMotorPC = (stamp - us0) * scale * 1e-9;
[tLepPC, timing] = fitLepClock(L.sample_index, L.time_pc_ns, pc0, ...
    clockBlockSec, fsLepNominal);
tLepPC = tLepPC - lepDelayMs * 1e-3;
tLepAll = (tLepPC - tMotorPC(1)) / (scale / 1000);
fsLep = 1 / median(diff(tLepAll));
assert(fcAcc > 0 && fcAcc < fsMotor/2 && fcLep > 0 && fcLep < fsLep/2, ...
    'Invalid filter cutoff.');

%% 4. Construct the offline Leptrino reference, exactly as in training
% Zero-phase LPF -> two gradients (second-order one-sided end formulas).
qSmooth = scipyStyleLPF(q, fsMotor, fcAcc, filterOrder);
alpha = gradient2(gradient2(qSmooth, 1/fsMotor), 1/fsMotor);

% Retain only overlapping times; never extrapolate measured reference.
overlap = tLepAll >= tMotor(1) & tLepAll <= tMotor(end);
tLep = tLepAll(overlap);
assert(numel(tLep) >= 100, 'Insufficient overlapping samples.');
mz = double(L.Mz_Nm_tare(overlap)); % Already tared; no second zero correction
alphaLep = interp1(tMotor, alpha, tLep, 'linear');
tauInertia = J_lep * alphaLep;
tauTrue = -(mz + tauInertia); % Inertia addition, then reaction-to-applied sign
tauRef = scipyStyleLPF(tauTrue, fsLep, fcLep, filterOrder);
tauNoInertia = scipyStyleLPF(-mz, fsLep, fcLep, filterOrder);

% The following interpolation is solely for evaluation on the reference grid.
% It does not modify or rerun the causal online estimator.
tauEst = interp1(tMotor, estMotor, tLep, 'linear');
speed = interp1(tMotor, double(M.speed_rad_s), tLep, 'linear');
speedHat = interp1(tMotor, double(M.velocity_hat_rad_s), tLep, 'linear');
position = interp1(tMotor, q, tLep, 'linear');
tauFB = interp1(tMotor, double(M.ak_output_torque_estimate_nm), tLep, 'linear');
tauFric = interp1(tMotor, double(M.tau_friction_hat_nm), tLep, 'linear');
err = tauEst - tauRef;

% Match the original prepare_dataset.py guard intervals.
guardAcc = max(0.25, 3/fcAcc);
guardLep = max(0.05, 3/fcLep);
valid = tLep >= tMotor(1)+guardAcc & tLep <= tMotor(end)-guardAcc & ...
        tLep >= tLep(1)+guardLep & tLep <= tLep(end)-guardLep;
assert(any(valid), 'No valid reference samples.');

%% 5. Quantitative evaluation (no lag optimization)
labels = {'All'; 'AbsSpeed_gt_0p2'; 'AbsSpeed_gt_0p6'; 'AbsSpeed_lt_0p1'};
masks = {valid; valid & abs(speed)>0.2; valid & abs(speed)>0.6; valid & abs(speed)<0.1};
A = zeros(numel(labels), 9);
for i = 1:numel(labels)
    A(i,:) = calcMetrics(tauRef(masks{i}), tauEst(masks{i}));
end
metrics = array2table(A, 'VariableNames', {'N','MSE_Nm2','RMSE_Nm', ...
    'MAE_Nm','Bias_Nm','Correlation','R2','MaxAbsError_Nm','ReferenceRMS_Nm'});
metrics = addvars(metrics, labels, 'Before', 1, 'NewVariableNames', 'Condition');

fprintf('\nExperiment: %s (%s)\n', experimentID, info.rfob_model.model_id);
fprintf('Motor: %d samples, %.4f Hz; duration %.4f s\n', height(M), fsMotor, tMotor(end));
fprintf('Leptrino: %d raw samples, %.4f Hz; %d valid comparison points\n', height(L), fsLep, nnz(valid));
fprintf('Teensy clock drift: %+.3f ppm\n', (scale/1000-1)*1e6);
fprintf('Leptrino arrival-fit residual: %.3f -> %.3f ms\n', timing.globalStdMs, timing.localStdMs);
fprintf('Inertia correction RMS: %.6f Nm\n', sqrt(mean(tauInertia(valid).^2)));
fprintf('RMSE before inertia correction: %.6f Nm\n', sqrt(mean((tauEst(valid)-tauNoInertia(valid)).^2)));
disp(metrics);
fprintf('Previously reproduced Python benchmark: N=33282, RMSE=0.125282883, r=0.977821693, R2=0.956005554\n');
% Use a loose numerical tolerance to flag wrong files/settings, not roundoff.
if nnz(valid) ~= 33282 || abs(metrics.RMSE_Nm(1)-0.125282883)>1e-5 || ...
        abs(metrics.Correlation(1)-0.977821693)>1e-5
    warning('Result differs from the previous Normal benchmark. Check raw data and settings.');
end

%% 6. Save processed data (same output directory as the script)
comparison = table(tLep, tauRef, tauEst, err, mz, tauTrue, tauNoInertia, ...
    tauInertia, position, speed, speedHat, tauFB, tauFric, valid, ...
    'VariableNames', {'Time_s','ReferenceTorque_Nm','RFOB_Nm','Error_Nm', ...
    'MzTare_Nm','UnfilteredReference_Nm','ReferenceWithoutInertia_Nm', ...
    'InertiaTorque_Nm','Position_rad','MotorSpeed_rad_s','EstimatedSpeed_rad_s', ...
    'AKTorqueFeedback_Nm','EstimatedFriction_Nm','Valid'});
writetable(comparison, fullfile(outputDir, 'RFOB_v2_normal_comparison.csv'));
writetable(metrics, fullfile(outputDir, 'RFOB_v2_normal_metrics.csv'));
save(fullfile(outputDir, 'RFOB_v2_normal_processed.mat'), 'experimentID', ...
    'tMotor','estMotor','tLep','tauRef','tauEst','valid','comparison','metrics', ...
    'q','alpha','fsMotor','fsLep','scale','timing','J_lep','fcAcc','fcLep','lepDelayMs','info');

%% 7. Poster-ready vector figures (separate SVG files)
% Plot measured reference and the UNFILTERED native 2 kHz online estimate.
% Both are restricted to the same valid time interval; no data are time shifted.
validTime = [tLep(find(valid,1,'first')), tLep(find(valid,1,'last'))];
makeTorqueFigure(tMotor, estMotor, tLep, tauRef, valid, validTime, ...
    [0 tMotor(end)], style, outputDir, 'RFOB_v2_normal_full');
for k = 1:size(style.zoom,1)
    makeTorqueFigure(tMotor, estMotor, tLep, tauRef, valid, validTime, ...
        style.zoom(k,:), style, outputDir, ['RFOB_v2_normal_' style.zoomNames{k}]);
end

% Density plot: vector hexagons, logarithmic bin counts (Matplotlib hexbin style).
x = tauRef(valid); y = tauEst(valid);
lim = style.scatterLim;
if isempty(lim), lim = ceil(max(abs([x;y]))*2)/2; end
assert(isscalar(lim) && lim>0, 'Invalid scatter axis limit.');
inside = abs(x)<=lim & abs(y)<=lim;
if ~all(inside), warning('%d points outside scatter limits.', nnz(~inside)); end
f = figure('Color','w','Units','centimeters','Position',[2 2 14 12], 'Renderer','painters');
ax = axes(f); hold(ax,'on');
hexDensity(ax,x(inside),y(inside),lim,style.hexGridSize);
plot(ax,[-lim lim],[-lim lim],'-','Color',style.estimateColor,'LineWidth',1.2);
finishScatter(ax,lim,style);
saveFigure(f,outputDir,'RFOB_v2_normal_scatter',style);

% Optional conventional scatter using actual alpha blending. PNG preserves
% appearance on a white background; FIG retains editable marker transparency.
f = figure('Color','w','Units','centimeters','Position',[2 2 12 12], 'Renderer','opengl');
ax = axes(f); hold(ax,'on');
scatter(ax,x,y,style.scatterMarkerSize,style.referenceColor,'filled', ...
    'MarkerFaceAlpha',style.scatterAlpha,'MarkerEdgeColor','none');
plot(ax,[-lim lim],[-lim lim],'-','Color',style.estimateColor,'LineWidth',1.2);
finishScatter(ax,lim,style);
set(f,'PaperPositionMode','auto','InvertHardcopy','off'); drawnow;
print(f,fullfile(outputDir,'RFOB_v2_normal_scatter_alpha.png'),'-dpng', ...
    sprintf('-r%d',style.scatterPNGdpi),'-opengl');
if style.saveFIG, savefig(f,fullfile(outputDir,'RFOB_v2_normal_scatter_alpha.fig')); end
fprintf('\nOutputs: %s\n', outputDir);

%% Local functions
function requireColumns(T, names)
    assert(all(ismember(names,T.Properties.VariableNames)), 'Required CSV columns missing.');
    for k = 1:numel(names)
        assert(all(isfinite(double(T.(names{k})))), 'Invalid data in %s', names{k});
    end
end

function [fitted, timing] = fitLepClock(idx, pc_ns, pcAnchor, blockSec, fsNominal)
    n = double(int64(idx)-int64(idx(1)));
    arrival = double(int64(pc_ns)-pcAnchor)*1e-9;
    assert(all(diff(arrival)>=0), 'Nonmonotonic Leptrino PC timestamps.');
    p = polyfit(n,arrival,1);
    a = p(1); b = p(2);
    assert(1/a>0.95*fsNominal && 1/a<1.05*fsNominal, 'Implausible sensor rate.');
    line = a*n+b;
    residual = arrival-line;
    block = max(100,round(blockSec*fsNominal));
    N = numel(n);
    K = max(1,round(N/block));
    % Exact numpy.array_split convention: first mod(N,K) blocks are longer.
    count = floor(N/K)*ones(K,1);
    count(1:mod(N,K)) = count(1:mod(N,K))+1;
    starts = [1; cumsum(count(1:end-1))+1];
    centers = zeros(K,1); offsets = zeros(K,1);
    for i = 1:K
        ids = starts(i):(starts(i)+count(i)-1);
        centers(i) = median(n(ids)); offsets(i) = median(residual(ids));
    end
    if K==1
        correction = repmat(offsets(1),N,1);
    else
        % Clamp to endpoints: numpy.interp uses constant extrapolation.
        correction = interp1(centers, offsets, min(max(n,centers(1)),centers(end)), 'linear');
    end
    fitted = line + correction;
    d = diff(fitted);
    assert(all(d>0) && max(abs(d/a-1))<=0.05, 'Irregular inferred sensor time.');
    timing.globalStdMs = std(residual,1)*1000;
    timing.localStdMs = std(arrival-fitted,1)*1000;
    timing.globalFitFsHz = 1/a;
end

function y = scipyStyleLPF(x, fs, fc, order)
    % Match scipy.signal.sosfiltfilt default odd reflection and DC initial state.
    % MATLAB filtfilt defaults may use a different endpoint extension length.
    x = double(x(:));
    [z,p,k] = butter(order,fc/(fs/2),'low');
    [sos,g] = zp2sos(z,p,k);
    sos(1,1:3) = g*sos(1,1:3);
    pad = 3*(2*size(sos,1)+1-min(nnz(sos(:,3)==0),nnz(sos(:,6)==0)));
    assert(numel(x)>pad, 'Signal too short for zero-phase filter.');
    xpad = [2*x(1)-x(pad+1:-1:2); x; 2*x(end)-x(end-1:-1:end-pad)];
    fwd = sosPass(xpad,sos);
    back = flipud(sosPass(flipud(fwd),sos));
    y = back(pad+1:end-pad);
end

function y = sosPass(x,sos)
    y = x;
    for k = 1:size(sos,1)
        a = sos(k,4:6)/sos(k,4); b = sos(k,1:3)/sos(k,4);
        h = sum(b)/sum(a);
        zi = [h-b(1); b(3)-a(3)*h]*y(1);
        y = filter(b,a,y,zi);
    end
end

function g = gradient2(x,dt)
    % Equivalent to numpy.gradient(x,dt,edge_order=2) for uniform samples.
    g = zeros(size(x));
    g(2:end-1) = (x(3:end)-x(1:end-2))/(2*dt);
    g(1) = (-3*x(1)+4*x(2)-x(3))/(2*dt);
    g(end) = (3*x(end)-4*x(end-1)+x(end-2))/(2*dt);
end

function a = calcMetrics(ref,est)
    e = est-ref; mse = mean(e.^2); N = numel(e);
    if N<2 || var(ref,1)==0 || var(est,1)==0
        r = NaN;
    else
        c = corrcoef(ref,est); r = c(1,2);
    end
    if N<1 || var(ref,1)==0, r2=NaN; else, r2=1-mse/var(ref,1); end
    if N<1, peak=NaN; else, peak=max(abs(e)); end
    a = [N,mse,sqrt(mse),mean(abs(e)),mean(e),r,r2,peak,sqrt(mean(ref.^2))];
end

function makeTorqueFigure(tm,est,tl,ref,valid,vt,xLimits,s,outDir,name)
    f = figure('Color','w','Units','centimeters', ...
        'Position',[2 2 s.widthCm s.heightCm], 'Renderer','painters');
    ax = axes(f); hold(ax,'on');
    % Limit points to window, retaining boundary neighbors for continuous traces.
    mr = valid & tl>=xLimits(1)-0.01 & tl<=xLimits(2)+0.01;
    mm = tm>=vt(1) & tm<=vt(2) & tm>=xLimits(1)-0.01 & tm<=xLimits(2)+0.01;
    assert(any(mr) && any(mm), 'Empty plot window: %s',name);
    p1 = plot(ax,tl(mr),ref(mr),'Color',s.referenceColor,'LineWidth',s.lineWidth);
    p2 = plot(ax,tm(mm),est(mm),'Color',s.estimateColor,'LineWidth',s.lineWidth);
    xlabel(ax,'Time [s]'); ylabel(ax,'External torque [Nm]');
    xlim(ax,xLimits);
    if ~isempty(s.yLim), ylim(ax,s.yLim); end
    applyStyle(ax,s);
    if s.showLegend
        legend(ax,[p1 p2],{'Leptrino (reference)','LuGre-RFOB (online)'}, ...
            'Location',s.legendLocation,'Box','off','FontSize',s.legendSize);
    end
    saveFigure(f,outDir,name,s);
end

function applyStyle(ax,s)
    set(ax,'FontName',s.font,'FontSize',s.fontSize,'LineWidth',1.0, ...
        'TickDir','out','Box','on','Color','w','XColor','k','YColor','k');
    if s.showGrid, grid(ax,'on'); else, grid(ax,'off'); end
end

function saveFigure(f,outDir,name,s)
    set(f,'PaperPositionMode','auto','InvertHardcopy','off');
    drawnow;
    print(f,fullfile(outDir,[name '.svg']),'-dsvg','-painters');
    if s.saveFIG, savefig(f,fullfile(outDir,[name '.fig'])); end
end


function finishScatter(ax,lim,s)
    axis(ax,'square'); xlim(ax,[-lim lim]); ylim(ax,[-lim lim]);
    xlabel(ax,'Measured external torque [Nm]');
    ylabel(ax,'Estimated external torque [Nm]');
    applyStyle(ax,s);
    set(ax,'Layer','top');
end

function hexDensity(ax,x,y,lim,nx)
    % Two interleaved grids, nearest-center assignment in hexagonal metric.
    % Similar to Matplotlib hexbin(gridsize=nx,bins='log',mincnt=1).
    assert(nx>=2 && nx==round(nx), 'hexGridSize must be an integer >=2.');
    ny = max(1,floor(nx/sqrt(3)));
    dx = 2*lim/nx; dy = 2*lim/ny;
    u = (x(:)+lim)/dx; v = (y(:)+lim)/dy;
    i1 = round(u); j1 = round(v); i2 = floor(u); j2 = floor(v);
    d1 = (u-i1).^2+3*(v-j1).^2;
    d2 = (u-i2-0.5).^2+3*(v-j2-0.5).^2;
    valid1 = i1>=0 & i1<=nx & j1>=0 & j1<=ny;
    valid2 = i2>=0 & i2<nx & j2>=0 & j2<ny;
    d1(~valid1)=Inf; d2(~valid2)=Inf;
    first = d1<=d2; second = ~first;
    n1=(nx+1)*(ny+1); n2=nx*ny;
    idx1=1+i1(first)*(ny+1)+j1(first);
    idx2=1+i2(second)*ny+j2(second);
    counts=[accumarray(idx1,ones(size(idx1)),[n1 1]); ...
            accumarray(idx2,ones(size(idx2)),[n2 1])];
    [j1g,i1g]=ndgrid(0:ny,0:nx); [j2g,i2g]=ndgrid(0:ny-1,0:nx-1);
    cx=-lim+dx*[i1g(:);i2g(:)+0.5];
    cy=-lim+dy*[j1g(:);j2g(:)+0.5];
    keep=counts>0; counts=counts(keep); cx=cx(keep); cy=cy(keep);
    assert(~isempty(counts),'No points in hexbin plotting range.');
    assert(sum(counts)==numel(x),'Hexbin count mismatch.');
    % Six vertices per bin; opaque fills remain vector-editable in SVG.
    hx=dx*[0.5 0.5 0 -0.5 -0.5 0];
    hy=dy*[-1/6 1/6 1/3 1/6 -1/6 -1/3];
    X=cx+hx; Y=cy+hy;
    vertices=[reshape(X.',[],1),reshape(Y.',[],1)];
    faces=reshape(1:numel(X),6,[]).';
    patch(ax,'Faces',faces,'Vertices',vertices,'FaceVertexCData',log10(counts), ...
        'FaceColor','flat','EdgeColor','none');
    % ColorBrewer Blues palette (light -> dark), interpolated to 256 colors.
    blues=[247 251 255;222 235 247;198 219 239;158 202 225;107 174 214; ...
        66 146 198;33 113 181;8 81 156;8 48 107]/255;
    colormap(ax,interp1(linspace(0,1,size(blues,1)),blues,linspace(0,1,256)));
    mx=max(log10(counts)); caxis(ax,[0 max(mx,eps)]);
    cb=colorbar(ax); tickCount=10.^(0:floor(mx));
    if numel(tickCount)==1 && max(counts)>1, tickCount=[1 max(counts)]; end
    cb.Ticks=log10(tickCount); cb.TickLabels=arrayfun(@(n)sprintf('%g',n),tickCount,'UniformOutput',false);
    cb.Label.String='Samples per bin (log scale)';
end
