%% Motor ID1 / 3-trial friction identification and speed-torque plots
% Standalone script, no Signal Processing or Optimization Toolbox required.
%
% DATA: 1LSBfric2_20261105_124255.csv, _145736.csv, _152337.csv
% USAGE:
%   1. Keep the 3 original CSV files in a data folder above this script.
%   2. Run MotorID1_Friction_SpeedTorque_Poster_Hexbin in MATLAB (R2020a or newer).
%   3. If CSVs are elsewhere, set dataDir to their folder below.
%
% DEFAULT OUTPUT: ./MotorID1_Poster_plots/ (PNG + vector SVG)
% OLD figures and tables can be enabled by flags, and use the OLD output folder
% ./MotorID1_MATLAB_plots/ separately. The prior script is NOT overwritten.
%
% Definitions:
%   Feedback torque: feedback_torque_estimate_Nm (NOT tau_cmd).
%   Angular velocity: speed_rad_s.
%   Acceleration: cubic Savitzky-Golay derivative of unwrapped position,
%                 window 100 ms (local polynomial, no toolboxes).
%   J_eff: least squares on paired 1 rad/s outbound/return bins (1..23),
%          across all three trials, not simply the given mechanical inertia.
%   Friction estimate: feedback torque - J_eff*acceleration.
%   Stribeck: tau=sign(w)*(Fc + (Fs-Fc)*exp(-(abs(w)/vs)^2) + B*abs(w))
%       Fs: median breakaway-last-static feedback from 3 x 2 events;
%       vs: set to 0.2 rad/s because it is NOT identified by this data.
%   Curve fit range: 0 <= abs(speed) < 21 rad/s, excluding high-speed knee.
%   POSTER plot: pale monochromatic blue hexbin of raw corrected return data;
%   same blue-outline white circles for 1 rad/s medians; same blue-outline
%   white diamonds for breakaway; dark navy solid common Stribeck fit.
%   Horizontal extent exactly +/-20 rad/s. No title.
%   Labels are 'Angular Velocity [rad/s]' / 'Friction Torque [Nm]'.
%
% IMPORTANT: internally estimated motor feedback torque is not a
% calibrated external torque measurement. Two runs end STOP_UNCONFIRMED.

clearvars; close all; clc;

%% User configuration
scriptDir = fileparts(mfilename('fullpath'));
dataDir = fullfile(scriptDir, '..', 'data'); % EDIT HERE if CSV files elsewhere
% OUTPUT SWITCHES (change only these flags for the usual workflow):
showPosterPlot = true;             % DEFAULT: display/export poster graph
showOriginalGraphs = false;        % legacy Figures 1-5: OFF by default
exportAnalysisCSVs = false;        % legacy CSVs: OFF by default
showPosterHexbin = true;           % pale-blue density background
showPosterMedians = true;          % 1 rad/s median circles
showPosterColorbar = true;         % sample count scale
posterHexColumns = 78;            % hexbin resolution along velocity axis

posterMaxSpeed = 20;               % graph stops at +/-20 rad/s
posterDir = fullfile(scriptDir, 'MotorID1_Poster_plots');
outDir = fullfile(scriptDir, 'MotorID1_MATLAB_plots'); % original, preserved
if showPosterPlot && ~exist(posterDir,'dir'), mkdir(posterDir); end
if (showOriginalGraphs || exportAnalysisCSVs) && ~exist(outDir,'dir')
    mkdir(outDir);
end
fileNames = { ...
    '1LSBfric2_20261105_124255.csv', ...
    '1LSBfric2_20261105_145736.csv', ...
    '1LSBfric2_20261105_152337.csv'};
labels = {'124255','145736','152337'};
% Prefer the configured folder, then CSVs alongside this script, then
% data/ folders in ancestor directories (also supports data_sync layouts).
if ~all(isfile(fullfile(dataDir,fileNames)))
    candidateDirs = {scriptDir};
    ancestorDir = scriptDir;
    while true
        candidateDirs{end+1} = fullfile(ancestorDir,'data'); %#ok<SAGROW>
        parentDir = fileparts(ancestorDir);
        if strcmp(parentDir,ancestorDir), break; end
        ancestorDir = parentDir;
    end
    for candidateIdx = 1:numel(candidateDirs)
        if all(isfile(fullfile(candidateDirs{candidateIdx},fileNames)))
            dataDir = candidateDirs{candidateIdx};
            break;
        end
    end
end
J_mechanical = 0.0118484;              % kg*m^2, provided ID1 inertia
sgWindow_ms = 100;
minSamplesPerBin = 12;
J_bin_range = 1:23;                    % inclusive lower bin numbers
modelMaxBin = 20;                      % model fits bin 0...20 (<21 rad/s)
vs_assumed = 0.2;                      % rad/s; NOT identifiable here
orange = [0.902, 0.525, 0.000];
blue = [0.090, 0.463, 0.722];
purple = [0.549, 0.263, 0.659];
trialMarkers = {'o','s','^'};

%% Load time series and compute velocity and acceleration from position
runs = repmat(struct(),1,numel(fileNames));
for k=1:numel(fileNames)
    filePath=fullfile(dataDir,fileNames{k});
    if ~isfile(filePath), error('CSV not found: %s',filePath); end
    D = readMotorCSV(filePath);
    t = double(D.time_us(:))*1e-6;
    dt = median(diff(t));
    if max(abs(diff(t)-dt)) > dt*0.05
        error('Nonuniform sampling in %s',fileNames{k});
    end
    q = double(D.position_unwrapped_rad(:));
    [vpos, alpha] = sgDerivatives(q,dt,sgWindow_ms);
    runs(k).label = labels{k};
    runs(k).filename = fileNames{k};
    runs(k).phase = double(D.phase(:));
    runs(k).step = double(D.phase_step(:));
    runs(k).speed = double(D.speed_rad_s(:));
    runs(k).feedback = double(D.feedback_torque_estimate_Nm(:));
    runs(k).command = double(D.target_torque_Nm(:));
    runs(k).q = q;
    runs(k).vpos = vpos;
    runs(k).alpha = alpha;
    runs(k).t = t;
    fprintf('Loaded %s: %d samples (%.2f sec)\n',fileNames{k},numel(t),t(end));
end

%% Identify breakaway, and find outbound/return paired speed-bin medians
% Positive motion: outbound phases 1,2; return phases 3,4,5.
% Negative motion: outbound phases 5,6; return phases 7,8.
paired = zeros(0,7);   % run, sign, bin, deltaTorque, deltaAlpha, nOut, nRet
breakData = zeros(0,6);% run, sign, staticStep, Fs, lastStaticCmd, movingCmd
for k=1:numel(runs)
    R = runs(k);
    for signDir = [1,-1]
        if signDir==1, bpPhase=1; else, bpPhase=5; end
        [lastStaticStep, Fs, lastCmd, firstCmd] = findBreakaway(R,bpPhase,signDir);
        breakData(end+1,:)=[k,signDir,lastStaticStep,Fs,lastCmd,firstCmd]; %#ok<SAGROW>
        mOut = sweepMask(R,signDir,'outbound');
        mRet = sweepMask(R,signDir,'return');
        for bin=J_bin_range
            mo = mOut & (signDir*R.speed>=bin) & (signDir*R.speed<bin+1);
            mr = mRet & (signDir*R.speed>=bin) & (signDir*R.speed<bin+1);
            no=nnz(mo); nr=nnz(mr);
            if no<minSamplesPerBin || nr<minSamplesPerBin, continue; end
            % Direction normalization is applied consistently to torque
            % and acceleration. Their ratio equals the signed-coordinate ratio.
            dTau = median(signDir*R.feedback(mo)) - median(signDir*R.feedback(mr));
            dAlpha = median(signDir*R.alpha(mo)) - median(signDir*R.alpha(mr));
            paired(end+1,:) = [k,signDir,bin,dTau,dAlpha,no,nr]; %#ok<SAGROW>
        end
    end
end
if isempty(paired), error('No matched outbound/return bins available'); end
J_eff = sum(paired(:,4).*paired(:,5))/sum(paired(:,5).^2);
common = paired(:,3)>=12 & paired(:,3)<=23;
J_common = sum(paired(common,4).*paired(common,5))/sum(paired(common,5).^2);
rms_mechanical = sqrt(mean((paired(:,4)-J_mechanical*paired(:,5)).^2));
rms_empirical  = sqrt(mean((paired(:,4)-J_eff*paired(:,5)).^2));
Fs_common = median(breakData(:,4));
fprintf('Pooled J_eff = %.8f kg*m^2; common 12..23 = %.8f\n',J_eff,J_common);
fprintf('RMS mismatch: physical J %.5f Nm --> empirical J %.5f Nm\n',rms_mechanical,rms_empirical);
fprintf('Fs median over 6 breakaway cases = %.6f Nm\n',Fs_common);

%% Bin the 3 runs for plotting: raw and samplewise inertia-corrected feedback
% Rows: run, sign, sweep (1=outbound, 2=return), speedBin,
%       medianAbsSpeed, signedRawTorque, signedCorrectedTorque, sampleCount
allBins = zeros(0,8);
for k=1:numel(runs)
    R=runs(k);
    corrected = R.feedback-J_eff*R.alpha;       % Correct BEFORE median
    for signDir=[1,-1]
        for sweepID=1:2
            if sweepID==1, sweep='outbound'; else, sweep='return'; end
            mask=sweepMask(R,signDir,sweep);
            for bin=0:33
                idx=mask&(signDir*R.speed>=bin)&(signDir*R.speed<bin+1);
                n=nnz(idx);
                if n<minSamplesPerBin, continue; end
                allBins(end+1,:) = [k,signDir,sweepID,bin, ...
                    median(signDir*R.speed(idx)), ...
                    median(R.feedback(idx)), median(corrected(idx)),n]; %#ok<SAGROW>
            end
        end
    end
end

%% Fit one symmetric Stribeck curve to all three corrected RETURN runs
% Since vs is not identified, fix vs. Fc and B are then linear parameters.
fitRows=allBins(allBins(:,3)==2 & allBins(:,4)<=modelMaxBin,:);
x=fitRows(:,5);
y=fitRows(:,2).*fitRows(:,7);          % torque magnitudes in both directions
E=exp(-(x./vs_assumed).^2);
A=[1-E, x];
beta=A\(y-Fs_common.*E);
Fc=beta(1); B=beta(2);
yPred=Fc+(Fs_common-Fc).*E+B.*x;
fitRMSE=sqrt(mean((y-yPred).^2));
fitR2=1-sum((y-yPred).^2)/sum((y-mean(y)).^2);
if Fc<0 || B<0 || Fc>Fs_common
    warning('Fit gave nonphysical Fc or B: inspect source data and fit range.');
end
fprintf('Common Stribeck: Fs=%.6f, Fc=%.6f, B=%.7f, vs=%.3f\n',Fs_common,Fc,B,vs_assumed);
fprintf('RMSE=%.5f Nm, R2=%.3f, N=%d binned points\n',fitRMSE,fitR2,numel(y));

%% POSTER FIGURE (DEFAULT: only plotted/output figure)
% This uses the SAME data selection and parameters as original Figure 3.
% Hexbins use every selected 2 kHz return-motion sample (not bin medians).
% Medians use the same 1-rad/s speed-binned data as in the original figure.
if showPosterPlot
    posterYLim = [-0.65,0.65];
    % All data use one coherent blue palette; distinguish by shape and layer.
    hexLowColor = [0.965, 0.979, 0.996]; % faintest blue, near white
    hexHighColor = [0.51, 0.69, 0.87];   % darkest density bin, still light
    markerEdgeColor = [0.15, 0.39, 0.66];
    fitColor = [0.065, 0.20, 0.37];      % navy blue
    markerFaceColor = [1, 1, 1];

    % Exactly the same return-motion samples as for the original Figure 3,
    % but without aggregating them: each real sample enters hexbin once.
    xHex = zeros(0,1);
    yHex = zeros(0,1);
    for k = 1:numel(runs)
        R = runs(k);
        corr = R.feedback - J_eff*R.alpha;
        for signDir = [1,-1]
            mask = sweepMask(R,signDir,'return') & ...
                abs(R.speed)<=posterMaxSpeed & ...
                corr>=posterYLim(1) & corr<=posterYLim(2);
            xHex = [xHex; R.speed(mask)]; %#ok<AGROW>
            yHex = [yHex; corr(mask)];    %#ok<AGROW>
        end
    end

    % 1-rad/s medians, same as the original Figure 3 for all trials/signs.
    mPoster = allBins(:,3)==2 & allBins(:,5)<=posterMaxSpeed;
    z = allBins(mPoster,:);
    xMeasured = z(:,2).*z(:,5);
    yMeasured = z(:,7);

    fig = figure('Name','Motor ID1 - poster friction model', ...
        'Color','w','Units','centimeters','Position',[2 2 20.5 12.8], ...
        'Renderer','painters');
    ax = axes('Parent',fig,'Position',[0.125 0.155 0.78 0.79]);
    hold(ax,'on');
    set(ax,'FontName','Arial','FontSize',13.5,'LineWidth',1.0, ...
        'TickDir','out','TickLength',[.010 .010], ...
        'Box','off','XColor',[.14 .16 .19],'YColor',[.14 .16 .19]);
    ax.XGrid = 'on'; ax.YGrid = 'on';
    ax.GridColor = [.83 .86 .89]; ax.GridAlpha = .43;
    ax.XMinorGrid = 'off'; ax.YMinorGrid = 'off';

    if showPosterHexbin
        % Implemented locally with patch(): no Statistics Toolbox, no hexbin()
        % installation or third-party MATLAB library is required.
        [~, hexMaxCount] = plotBlueHexbin(ax,xHex,yHex, ...
            [-posterMaxSpeed,posterMaxSpeed],posterYLim, ...
            posterHexColumns,hexLowColor,hexHighColor);
        % A legend proxy keeps a clean, single legend entry for density.
        hHex = plot(ax,nan,nan,'h','LineStyle','none','MarkerSize',10, ...
            'MarkerFaceColor',[.72 .84 .94], ...
            'MarkerEdgeColor','none', 'DisplayName','Measurements (hexbin)');
        if showPosterColorbar
            cb = colorbar(ax,'eastoutside');
            cb.Label.String = 'Samples per hexagon';
            cb.Label.FontName = 'Arial';
            cb.Label.FontSize = 10;
            cb.FontSize = 9.5;
            cb.Box = 'off';
            % Colors are log10(count); show readable actual sample counts.
            candidates = [1 2 5 10 20 50 100 200 500 1000 2000 5000];
            tickCounts = candidates(candidates<=hexMaxCount);
            if isempty(tickCounts), tickCounts=1; end
            cb.Ticks = log10(tickCounts);
            cb.TickLabels = arrayfun(@num2str,tickCounts,'UniformOutput',false);
        end
    end

    if showPosterMedians
        hMeasured = scatter(ax,xMeasured,yMeasured,48, ...
            'Marker','o','MarkerFaceColor',markerFaceColor, ...
            'MarkerEdgeColor',markerEdgeColor,'LineWidth',1.25, ...
            'DisplayName','1 rad/s bin medians');
    end

    % Smooth signed model curves: never join positive/negative at omega=0.
    speedGrid = linspace(1e-4,posterMaxSpeed,1000)';
    frictionMag = Fc + (Fs_common-Fc).* ...
        exp(-(speedGrid./vs_assumed).^2) + B.*speedGrid;
    hFit = plot(ax,speedGrid,frictionMag,'-', ...
        'Color',fitColor,'LineWidth',3.1,'DisplayName','Stribeck fit');
    plot(ax,-speedGrid,-frictionMag,'-', ...
        'Color',fitColor,'LineWidth',3.1,'HandleVisibility','off');

    % Same WHITE FILL / BLUE OUTLINE as the median circles; diamond shape
    % alone distinguishes last-static breakaway measurements.
    breakTorque = breakData(:,2).*breakData(:,4);
    hBreak = scatter(ax,zeros(size(breakTorque)),breakTorque,77, ...
        'Marker','d','MarkerFaceColor',markerFaceColor, ...
        'MarkerEdgeColor',markerEdgeColor,'LineWidth',1.6, ...
        'DisplayName','Breakaway');

    xlim(ax,[-posterMaxSpeed posterMaxSpeed]);
    ylim(ax,posterYLim);
    xticks(ax,-20:5:20);
    yticks(ax,-0.6:0.2:0.6);
    xlabel(ax,'Angular Velocity [rad/s]', ...
        'FontName','Arial','FontSize',16,'FontWeight','normal');
    ylabel(ax,'Friction Torque [Nm]', ...
        'FontName','Arial','FontSize',16,'FontWeight','normal');
    % NO title and NO trial/direction/sweep labels.
    legHandles=[hFit hBreak];
    legNames={'Stribeck fit','Breakaway'};
    if showPosterMedians
        legHandles=[hMeasured legHandles];
        legNames=[{'1 rad/s bin medians'},legNames];
    end
    if showPosterHexbin
        legHandles=[hHex legHandles];
        legNames=[{'Measurements (hexbin)'},legNames];
    end
    lg=legend(ax,legHandles,legNames,'Location','northwest', ...
        'FontName','Arial','FontSize',11.0,'Box','off');
    if isprop(lg,'ItemTokenSize'), lg.ItemTokenSize = [20 12]; end

    % New filename, separate from the old median-only poster export.
    savePlot(fig,posterDir,'MotorID1_Friction_Poster_Hexbin');
    fprintf('POSTER: %d raw samples in hexbin; %d medians; xlim +/-%.1f rad/s.\n', ...
        numel(xHex),numel(xMeasured),posterMaxSpeed);
end

if showOriginalGraphs
%% Figure 1: all 3 runs, RAW feedback: outbound orange / return blue
fig=figure('Color','w','Position',[50,50,1180,650]);
for j=1:2
    if j==1,sgn=1;ttl='Positive rotation';else,sgn=-1;ttl='Negative rotation';end
    ax=subplot(1,2,j);hold(ax,'on'); grid(ax,'on');
    plotSweepBins(ax,allBins,sgn,6,trialMarkers,orange,blue,labels);
    drawBreakaway(ax,breakData,sgn,purple);
    xlabel(ax,'Angular velocity \omega (rad/s)');
    ylabel(ax,'Motor feedback torque (Nm)');
    title(ax,ttl); xlim(ax,[-33,33]); ylim(ax,[-3.1,3.1]);
    if j==1, legend(ax,'Location','northwest','FontSize',8);end
end
sgtitle('Motor ID1: speed vs raw feedback torque | 3 trials');
savePlot(fig,outDir,'01_speed_vs_feedback_raw');

%% Figure 2: all 3 runs, corrected feedback: outbound / return
fig=figure('Color','w','Position',[50,50,1180,650]);
for j=1:2
    if j==1,sgn=1;ttl='Positive rotation';else,sgn=-1;ttl='Negative rotation';end
    ax=subplot(1,2,j);hold(ax,'on');grid(ax,'on');
    plotSweepBins(ax,allBins,sgn,7,trialMarkers,orange,blue,labels);
    drawBreakaway(ax,breakData,sgn,purple);
    xlabel(ax,'Angular velocity \omega (rad/s)');
    ylabel(ax,'Feedback - J_{eff}\alpha (Nm)');
    title(ax,ttl); xlim(ax,[-33,33]); ylim(ax,[-1.6,1.6]);
    if j==1,legend(ax,'Location','northwest','FontSize',8);end
end
sgtitle(sprintf('Motor ID1: corrected torque | J_{eff}=%.7f kg m^2',J_eff));
savePlot(fig,outDir,'02_speed_vs_torque_corrected');

%% Figure 3: return 1-rad/s bin medians (dotted) + common Stribeck (solid)
fig=figure('Color','w','Position',[40,40,1200,620]);
ax=axes(fig);hold(ax,'on');grid(ax,'on');
for signDir=[1,-1]
    for k=1:numel(runs)
        z=allBins(allBins(:,1)==k&allBins(:,2)==signDir&allBins(:,3)==2,:);
        z=sortrows(z,5);
        if isempty(z),continue;end
        plot(ax,signDir*z(:,5),z(:,7),':','Color',blue, ...
             'Marker',trialMarkers{k},'MarkerSize',4,'LineWidth',1.4, ...
             'DisplayName',sprintf('Return %s, sign %+d, 1 rad/s medians',labels{k},signDir));
    end
end
omega=linspace(0.001,21,600)';
f=Fc+(Fs_common-Fc)*exp(-(omega/vs_assumed).^2)+B*omega;
plot(ax,omega,f,'-','Color',blue,'LineWidth',2.8,'DisplayName','Common symmetric Stribeck fit');
plot(ax,-omega,-f,'-','Color',blue,'LineWidth',2.8,'HandleVisibility','off');
drawBreakaway(ax,breakData,0,purple);
xline(ax,-21,':','Fit limit','Color',[.6,.6,.6],'LabelOrientation','horizontal','HandleVisibility','off');
xline(ax, 21,':','Fit limit','Color',[.6,.6,.6],'LabelOrientation','horizontal','HandleVisibility','off');
xlabel(ax,'Signed angular velocity \omega (rad/s)');
ylabel(ax,'Inertia-corrected feedback torque (Nm)');
xlim(ax,[-33,33]);ylim(ax,[-.8,.8]);
title(ax,sprintf('3-run Stribeck | Fs=%.3f, Fc=%.3f Nm; B=%.5f; vs=%.2f (fixed)',Fs_common,Fc,B,vs_assumed));
legend(ax,'Location','northwest','NumColumns',2,'FontSize',8);
savePlot(fig,outDir,'03_speed_vs_torque_Stribeck');

%% Figure 4: J_eff by speed bin for each run/direction
fig=figure('Color','w','Position',[40,40,1100,760]);
for j=1:2
    if j==1,sgn=1;ttl='Positive rotation';else,sgn=-1;ttl='Negative rotation';end
    ax=subplot(2,1,j);hold(ax,'on');grid(ax,'on');
    for k=1:numel(runs)
        z=paired(paired(:,1)==k&paired(:,2)==sgn,:);
        plot(ax,z(:,3)+.5,z(:,4)./z(:,5),'-','Marker',trialMarkers{k}, ...
             'LineWidth',1.2,'MarkerSize',4,'DisplayName',labels{k});
    end
    yline(ax,J_mechanical,'--','J independent','Color',[.3,.3,.3], 'HandleVisibility','off');
    yline(ax,J_eff,'-','J_{eff} pooled','Color',purple,'HandleVisibility','off');
    yline(ax,J_common,':','J_{eff} common-range','Color',blue,'HandleVisibility','off');
    ylabel(ax,'Effective J (kg m^2)');title(ax,ttl);
    xlim(ax,[1,24]);ylim(ax,[0.005,0.016]);
    if j==1,legend(ax,'Location','northwest');end
end
xlabel('Absolute velocity |\omega| (rad/s)');
sgtitle('Motor ID1: speed dependence of empirical effective inertia');
savePlot(fig,outDir,'04_Jeff_by_speed');

%% Figure 5: measurement scatter (downsampled, not median) with sweep colors
fig=figure('Color','w','Position',[40,40,1150,650]);
ax=axes(fig);hold(ax,'on');grid(ax,'on');
for k=1:numel(runs)
    R=runs(k);
    for signDir=[1,-1]
        for sweepID=1:2
            if sweepID==1,col=orange;sw='outbound';else,col=blue;sw='return';end
            ids=find(sweepMask(R,signDir,sw));
            ids=ids(1:35:end);
            if isempty(ids),continue;end
            scatter(ax,R.speed(ids),R.feedback(ids)-J_eff*R.alpha(ids), ...
                    4,col,'filled','MarkerFaceAlpha',0.12,'MarkerEdgeAlpha',0.12, ...
                    'HandleVisibility','off');
        end
    end
end
h1=plot(ax,nan,nan,'.','Color',orange,'MarkerSize',14,'DisplayName','Outbound samples (+/-)');
h2=plot(ax,nan,nan,'.','Color',blue,'MarkerSize',14,'DisplayName','Return samples (+/-)');
legend(ax,[h1,h2],'Location','northwest');
xlabel(ax,'Motor angular velocity \omega (rad/s)');
ylabel(ax,'Feedback - J_{eff}\alpha (Nm)');
title(ax,'3 trials: downsampled speed-torque samples (no binning)');
xlim(ax,[-33,33]);ylim(ax,[-1.7,1.7]);
savePlot(fig,outDir,'05_speed_vs_torque_samples');

end % showOriginalGraphs

if exportAnalysisCSVs
%% Export numerical summaries
pairTable=array2table(paired,'VariableNames', ...
    {'trial_idx','direction_sign','speed_bin_rad_s','delta_tau_Nm','delta_alpha_rad_s2','n_out','n_return'});
pairTable.J_eff_per_bin_kgm2=pairTable.delta_tau_Nm./pairTable.delta_alpha_rad_s2;
writetable(pairTable,fullfile(outDir,'paired_bins_Jeff.csv'));
binTable=array2table(allBins,'VariableNames', ...
    {'trial_idx','direction_sign','sweep_id','speed_bin_rad_s','abs_speed_median_rad_s','feedback_median_signed_Nm','corrected_median_signed_Nm','n_samples'});
writetable(binTable,fullfile(outDir,'speed_torque_bin_medians.csv'));
breakTable=array2table(breakData,'VariableNames', ...
    {'trial_idx','direction_sign','static_step','Fs_abs_Nm','last_static_command_Nm','first_motion_command_Nm'});
writetable(breakTable,fullfile(outDir,'breakaway.csv'));
coeff=table(J_eff,J_common,J_mechanical,Fs_common,Fc,B,vs_assumed,fitRMSE,fitR2,numel(y), ...
    'VariableNames',{'J_eff_kgm2','J_commonrange_kgm2','J_independent_kgm2','Fs_Nm','Fc_Nm','B_Nm_srad','vs_fixed_rad_s','fit_RMSE_Nm','fit_R2','fit_n_run_bins'});
writetable(coeff,fullfile(outDir,'common_Stribeck_coefficients.csv'));
fid=fopen(fullfile(outDir,'README_results.txt'),'w');
fprintf(fid,'Motor ID1 / MATLAB plots from the 3 original experiment CSVs\n');
fprintf(fid,'J_eff = %.9f; J_common 12..23 = %.9f kg*m^2\n',J_eff,J_common);
fprintf(fid,'Fs = %.6f; Fc = %.6f Nm; B = %.7f Nm*s/rad; vs=%.3f rad/s (FIXED, NOT IDENTIFIED)\n',Fs_common,Fc,B,vs_assumed);
fprintf(fid,'RMSE=%.5f Nm, R^2=%.4f, n=%d run-bin observations\n',fitRMSE,fitR2,numel(y));
fprintf(fid,'Primary fit: RETURN sweep, 0..20 rad/s bins (no high-speed knee).\n');
fprintf(fid,'orange=outbound both directions; blue=return both directions; purple=breakaway.\n');
fprintf(fid,'Dotted lines=1 rad/s median; solid line=Stribeck model.\n');
fprintf(fid,'WARNING: J_eff and friction are based on internal torque feedback, NOT external true torque.\n');
fclose(fid);

fprintf('\nCompleted legacy CSV export to: %s\n',outDir);

end % exportAnalysisCSVs

if showPosterPlot
    fprintf('Poster files in: %s\n', posterDir);
end

%% Local functions (MATLAB R2016b or newer)
function D=readMotorCSV(filename)
    % CSV begins with '#' metadata lines and ends with '#' status lines.
    % textscan handles both and avoids dependency on readtable import inference.
    fid=fopen(filename,'r');
    if fid<0,error('Cannot open %s',filename);end
    cleanup=onCleanup(@()fclose(fid));
    header='';
    while true
        str=fgetl(fid);
        if ~ischar(str),error('No CSV header in %s',filename);end
        if isempty(strtrim(str)) || startsWith(strtrim(str),'#'),continue;end
        header=str;break;
    end
    names=strsplit(strtrim(header),',');
    format=['%s',repmat('%f',1,numel(names)-1)];
    C=textscan(fid,format,'Delimiter',',','CommentStyle','#', ...
        'CollectOutput',true,'TreatAsEmpty',{'nan','NaN','NAN'}, ...
        'ReturnOnError',false);
    numeric=C{2};
    if size(numeric,2)~=numel(names)-1
        error('Could not read all numeric columns in %s',filename);
    end
    D=struct();
    for k=2:numel(names)
        nm=strtrim(names{k});
        D.(nm)=numeric(:,k-1);
    end
end

function [vel,acc]=sgDerivatives(q,dt,window_ms)
    % Weighted polynomial derivative identical to SG interior coefficients.
    % At both edges fit a local polynomial (scipy.signal.savgol_filter mode='interp').
    q=double(q(:));
    win=max(9,round(window_ms*1e-3/dt));
    if mod(win,2)==0,win=win+1;end
    h=(win-1)/2;
    tt=(-h:h)'*dt;
    V=[ones(win,1),tt,tt.^2,tt.^3];
    B=pinv(V);
    coeffVel=B(2,:)';
    coeffAcc=2*B(3,:)';
    vel=conv(q,flipud(coeffVel),'same');
    acc=conv(q,flipud(coeffAcc),'same');
    ix=(1:win)';
    for k=1:h
        left=Vedge((ix-k)*dt,q(1:win));
        vel(k)=left(2);acc(k)=2*left(3);
        rightStart=numel(q)-win+1;
        offset=((rightStart-1+ix)-(numel(q)-k+1))*dt;
        right=Vedge(offset,q(rightStart:end));
        vel(end-k+1)=right(2);acc(end-k+1)=2*right(3);
    end
end

function c=Vedge(t,q)
    A=[ones(numel(t),1),t,t.^2,t.^3];
    c=A\q;
end

function mask=sweepMask(R,signDir,sweep)
    if strcmp(sweep,'outbound')
        if signDir==1,validPhase=ismember(R.phase,[1,2]);
        else,validPhase=ismember(R.phase,[5,6]);end
    elseif strcmp(sweep,'return')
        if signDir==1,validPhase=ismember(R.phase,[3,4,5]);
        else,validPhase=ismember(R.phase,[7,8]);end
    else,error('Unknown sweep type');end
    mask=validPhase & (signDir*R.vpos>0.45) & (signDir*R.speed>0);
end

function [lastStep, Fs, prevCmd,firstCmd]=findBreakaway(R,phaseNo,signDir)
    for k=1:63
        qidx=find(R.phase==phaseNo & R.step==k);
        qnext=find(R.phase==phaseNo & R.step==k+1);
        if isempty(qidx) || isempty(qnext),continue;end
        moved=signDir*(R.q(qidx(end))-R.q(qidx(1)))*180/pi;
        if moved>1 && median(signDir*R.speed(qnext))>0.5
            prev=R.phase==phaseNo & R.step==k-1;
            lastStep=k-1;
            Fs=median(signDir*R.feedback(prev));
            prevCmd=median(R.command(prev));
            firstCmd=median(R.command(qidx));
            return;
        end
    end
    error('Breakaway not detected (phase %d, direction %+d)',phaseNo,signDir);
end

function plotSweepBins(ax,allBins,signDir,colIndex,markers,colOut,colRet,labels)
    for sweep=1:2
        if sweep==1,col=colOut;name='Outbound';else,col=colRet;name='Return';end
        for k=1:numel(labels)
            z=allBins(allBins(:,1)==k&allBins(:,2)==signDir&allBins(:,3)==sweep,:);
            z=sortrows(z,5);
            if isempty(z),continue;end
            plot(ax,signDir*z(:,5),z(:,colIndex),':','Color',col, ...
                'Marker',markers{k},'MarkerSize',3.5,'LineWidth',1.6, ...
                'DisplayName',sprintf('%s %s',name,labels{k}));
        end
    end
end

function drawBreakaway(ax,bd,signDir,color)
    if signDir==0,sel=true(size(bd,1),1);else,sel=(bd(:,2)==signDir);end
    z=bd(sel,:);
    if signDir==0,torque=z(:,4).*z(:,2);else,torque=signDir*z(:,4);end
    scatter(ax,zeros(size(torque)),torque,55,color,'d','filled', ...
        'MarkerEdgeColor','w','DisplayName','Breakaway (last static feedback)');
end

function savePlot(fig,outDir,name)
    % MATLAB R2020a+ exportgraphics supports SVG and PNG. Fallback uses print.
    set(fig,'Color','w');
    png=fullfile(outDir,[name,'.png']);
    svg=fullfile(outDir,[name,'.svg']);
    try
        exportgraphics(fig,png,'Resolution',240);
        exportgraphics(fig,svg,'ContentType','vector');
    catch
        print(fig,png,'-dpng','-r240');
        print(fig,svg,'-dsvg');
    end
    fprintf('Saved %s(.png/.svg)\n',name);
end


function [hexPatch,maxCount] = plotBlueHexbin(ax,x,y,xRange,yRange,nColumns,lowColor,highColor)
    % Draw a staggered, pointy-top hexagonal grid with native MATLAB patch.
    % Hexagon centers are assigned by minimum 2D distance in hex-grid units.
    % Face colors are log10(sample count): monochromatic, very pale blues.
    % This function is self-contained and uses no additional toolboxes.
    x=x(:); y=y(:);
    keep=isfinite(x) & isfinite(y) & ...
        x>=xRange(1) & x<=xRange(2) & y>=yRange(1) & y<=yRange(2);
    x=x(keep); y=y(keep);
    if isempty(x)
        error('No valid samples available for poster hexbin');
    end
    width=(xRange(2)-xRange(1))/nColumns;
    nRows=round(nColumns*0.70);
    height=(yRange(2)-yRange(1))/(0.75*nRows);
    rowApprox=round((y-yRange(1))/(0.75*height));
    bestDist=inf(size(x));bestRow=zeros(size(x));bestCol=zeros(size(x));
    for step=-1:1
        rr=rowApprox+step;
        stagger=0.5*mod(rr,2);
        cc=round((x-xRange(1))/width-0.5-stagger);
        cx=xRange(1)+(cc+0.5+stagger)*width;
        cy=yRange(1)+rr*(0.75*height);
        % The triangular lattice has vertical edge-height ratio sqrt(4/3).
        dist2=((x-cx)/width).^2 + (4/3)*((y-cy)/height).^2;
        select=dist2<bestDist;
        bestDist(select)=dist2(select);
        bestRow(select)=rr(select);bestCol(select)=cc(select);
    end
    % Include a 1-cell margin to preserve outermost hexagons before clipping.
    bestRow=max(-1,min(nRows+1,bestRow));
    bestCol=max(-1,min(nColumns+1,bestCol));
    n1=nColumns+3;n2=nRows+3;
    lin=sub2ind([n1 n2],bestCol+2,bestRow+2);
    countAll=accumarray(lin,1,[n1*n2,1]);
    active=find(countAll>0);
    counts=countAll(active);
    [co,ro]=ind2sub([n1 n2],active);
    co=co-2;ro=ro-2;
    cx=xRange(1)+(co+0.5+0.5*mod(ro,2))*width;
    cy=yRange(1)+ro*(0.75*height);
    % Six vertices per pointy-top hexagon, with no visible polygon strokes.
    vx=bsxfun(@plus,cx,width*[0 .5 .5 0 -.5 -.5]);
    vy=bsxfun(@plus,cy,height*[.5 .25 -.25 -.5 -.25 .25]);
    vertices=[reshape(vx.',[],1),reshape(vy.',[],1)];
    faces=reshape(1:(6*numel(counts)),6,[]).';
    C=log10(counts);
    hexPatch=patch(ax,'Faces',faces,'Vertices',vertices, ...
        'FaceVertexCData',C,'FaceColor','flat','CDataMapping','scaled', ...
        'EdgeColor','none','HandleVisibility','off');
    nColor=256;
    gradient=linspace(0,1,nColor).';
    cmap=bsxfun(@times,1-gradient,lowColor)+bsxfun(@times,gradient,highColor);
    colormap(ax,cmap);
    maxCount=max(counts);
    caxis(ax,[0,max(0.0001,log10(maxCount))]);
end
