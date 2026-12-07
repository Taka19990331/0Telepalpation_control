function plot_RFOB_poster_Q20()
% ID2, v2 Q2 Normal trial: reproduce poster figures from original raw logs.
% Run: plot_RFOB_poster_Q20
% Requires Signal Processing Toolbox. FIG saved by default; optional vector SVG export.

%% Settings (edit here)
root = 'C:\0Telepalpation_control\AK80-Leptrino_exp_sync\data';
experiment = '20261205_155047_766308';
dataDir = fullfile(root, experiment);
outDir = fileparts(mfilename('fullpath')); % next to this .m file
if isempty(outDir), outDir = pwd; end
if ~exist(outDir,'dir'), mkdir(outDir); end
Q_Hz = 20; Fs = 2000; J = 0.0116806; Jlep = 0.0005005655;
accLPF = 10; sensorLPF = 50; oldLPF = 50;
zoomRanges = [6 11; 18 23];
showFigures = true;
saveSVGImages = false; % FIG files are always saved; set true to also export vector SVG
makeFull = true; makeZoom = true; makeHexbin = true;
% Added poster performance figures (toggle independently).
makeSpeedRMSE = true;
speedRMSEWithLPF = true; % also export a 3-model version
makeErrorPSD = true;
errorPSDWithLPF = false; % optional third curve
errorPSDWide = false;   % optional 0.25-500 Hz reference-limited view
speedEdges = [0 0.1 0.2 0.6 1 2 5 10 Inf];
FsPSD = 1000; welchSeconds = 4; welchOverlap = 0.5;

hexGridSize = 62; % same as previous Python hexbin preview
hexMinCount = 1;  % retain every occupied hexagon
hexCombined = true; hexIndividual = true;
% All curves included in y limits, especially native 2 kHz Stribeck raw.
fullSymmetric = true; torquePad = 0.05; zoomPad = 0.05;
% Same colors and line weights as previous poster SVGs.
C.sensor = [0 0 0]; C.opt = [31 119 180]/255; C.str = [122 61 184]/255;
C.pos = [68 68 68]/255; C.vel = [20 138 132]/255;
C.rawAlpha = 0.22; C.raw = (1-C.rawAlpha)*[1 1 1]+C.rawAlpha*C.str;
% White-background blended color for reliable vector-only SVG export.
F.axis = 30; F.tick = 26; F.legend = 20; F.hexTitle = 18; F.hexLabel = 18; F.hexTick = 15; F.hexColorbar = 13;
W = [2.8 2.3 1.5 2.3]; % sensor, optimized, raw, LPF
vis = 'off'; if showFigures, vis = 'on'; end

%% Load original experiment; do not use already resampled synchronized CSV.
assert(isfolder(dataDir), 'Experiment folder not found: %s',dataDir);
M = readtable(fullfile(dataDir,'teensy_raw.csv'));
L = readtable(fullfile(dataDir,'leptrino_raw.csv'));
S = jsondecode(fileread(fullfile(dataDir,'sync_info.json')));
meta = fileread(fullfile(dataDir,'teensy_raw_metadata.txt'));
assert(contains(meta,'motor_id=2') && contains(meta,'model_id=v2_Q2'), 'Expected motor ID2 / v2_Q2.');
assert(all(diff(M.sample_index)==1) && all(diff(L.sample_index)==1),'Sample index gap');
assert(all(diff(M.timestamp_us)==500) && all(diff(M.feedback_sequence)==1),'Unexpected motor timing or frame reuse');
t = (double(M.timestamp_us)-double(M.timestamp_us(1)))*1e-6;
q = double(M.position_rad); w = double(M.speed_rad_s);
fb = double(M.ak_output_torque_estimate_nm); opt = double(M.tau_ext_hat_nm);
assert(all(isfinite([q;w;fb;opt;L.Mz_Nm_tare])) && all(abs(diff(q))<pi),'Invalid signal or position wrap');

%% Synchronization: same pre/post affine + local median residual fit as prepare_dataset.py.
pre = S.sync_pre; post = S.sync_post;
scale = (double(post.representative_pc_ns)-double(pre.representative_pc_ns))/ ...
    (double(post.representative_teensy_us)-double(pre.representative_teensy_us));
assert(scale>990 && scale<1010,'Invalid clock slope');
mp0 = (double(M.timestamp_us(1))-double(pre.representative_teensy_us))*scale*1e-9;
n = double(L.sample_index)-double(L.sample_index(1));
arrival = (double(L.time_pc_ns)-double(pre.representative_pc_ns))*1e-9;
assert(all(diff(arrival)>=0),'Nonmonotonic sensor timestamps');
pfit = polyfit(n,arrival,1); nominal = polyval(pfit,n); residual = arrival-nominal;
assert(1/pfit(1)>1140 && 1/pfit(1)<1260,'Unexpected sensor sampling rate');
N = numel(n); K = max(1,round(N/(2*1200))); sizes = floor(N/K)*ones(K,1);
sizes(1:mod(N,K)) = sizes(1:mod(N,K))+1;
centers = zeros(K,1); offsets = centers; st = 1;
for k=1:K
    ix = st:st+sizes(k)-1; centers(k)=median(n(ix)); offsets(k)=median(residual(ix)); st=ix(end)+1;
end
if K==1, local = repmat(offsets,N,1); else
    local = interp1(centers,offsets,min(max(n,centers(1)),centers(end)),'linear');
end
lepPC = nominal+local;
assert(all(diff(lepPC)>0),'Invalid estimated sensor times');
tlAll = (lepPC-mp0)/(scale/1000);
FsL = 1/median(diff(tlAll));
keep = tlAll>=t(1) & tlAll<=t(end); tl = tlAll(keep);

%% Leptrino reference (noncausal processing is ONLY for reference and display LPF).
qs = lpfZeroPhase(q,accLPF,Fs);
a = gradientSecondOrder(gradientSecondOrder(qs,1/Fs),1/Fs);
refUnfiltered = -(double(L.Mz_Nm_tare(keep))+Jlep*interp1(t,a,tl,'linear'));
ref = lpfZeroPhase(refUnfiltered,sensorLPF,FsL);
valid = tl>=t(1)+0.3 & tl<=t(end)-0.3 & tl>=tl(1)+0.06 & tl<=tl(end)-0.06;
assert(any(valid),'No valid labels');

%% Conventional Stribeck RFOB: old Controller updateWithFriction, ID2 parameters.
% No gravity term (single motor), no bias correction, no dead zone.
% Native 2 kHz causal replay. The optimized estimate is read from the online log.
tc = 0.410719*ones(size(w)); ts = 0.527041*ones(size(w));
vs = 0.473325*ones(size(w)); B = 0.00341074*ones(size(w));
pos = w>0; tc(pos)=0.459212; ts(pos)=0.526341; vs(pos)=0.474762; B(pos)=0.00218903;
fric = sign(w).*(tc+(ts-tc).*exp(-(w./vs).^2))+B.*w;
G = 2*pi*Q_Hz; qa = 1-exp(-G/Fs);
u = fb-fric+J*G*w; raw = zeros(size(w)); state = J*G*w(1);
for k=2:numel(w)
    state = state+qa*(u(k)-state); raw(k)=J*G*w(k)-state;
end
oldSmooth = lpfZeroPhase(raw,oldLPF,Fs);
rawI = interp1(t,raw,tl,'linear'); optI = interp1(t,opt,tl,'linear'); smoothI = interp1(t,oldSmooth,tl,'linear');

%% Metrics on identical valid Leptrino timestamps (no lag optimization).
Y = [rawI(valid), smoothI(valid), optI(valid)]; R = ref(valid); E = Y-R;
RMSE = sqrt(mean(E.^2,1))'; MAE = mean(abs(E),1)'; rho = zeros(3,1);
for k=1:3, rr=corrcoef(R,Y(:,k)); rho(k)=rr(1,2); end
metrics = table({'Stribeck raw'; 'Stribeck + LPF'; 'Optimized online'},RMSE,MAE,rho, ...
    'VariableNames',{'Model','RMSE_Nm','MAE_Nm','Correlation'});
disp(metrics); fprintf('Raw native range: %.6f to %.6f Nm\n',min(raw),max(raw));
fprintf('Valid samples: %d / %d; FsL: %.3f Hz\n',nnz(valid),numel(tl),FsL);
writetable(metrics,fullfile(outDir,'poster_q20_metrics.csv'));
writetable(table(tl,ref,rawI,smoothI,optI,valid),fullfile(outDir,'poster_q20_comparison_data.csv'));

%% Full overlay (native motor timeline; no clipping or decimation).
if makeFull
    fig = newFig(vis,[15 4.8]); ax = axes(fig); hold(ax,'on');
    H = drawTorque(ax,t,raw,oldSmooth,opt,tl,ref,C,W,F,[t(1) t(end)],torquePad,fullSymmetric);
    xlabel(ax,'Time [s]','FontSize',F.axis); 
    legend(ax,H,{'Torque sensor','Optimized RFOB','Stribeck-RFOB raw','Stribeck-RFOB + 50 Hz LPF'}, ...
        'Location','northwest','FontSize',F.legend,'Box','on','AutoUpdate','off');
    savePosterFigure(fig,outDir,saveSVGImages,'poster_q20_full_overlay.svg');
end

%% Zoom overlays with raw position and raw velocity on two separate y axes.
if makeZoom
    names={'poster_q20_zoom_low_speed_dualaxis.svg','poster_q20_zoom_dynamic_dualaxis.svg'};
    for k=1:size(zoomRanges,1)
        xr=zoomRanges(k,:); assert(xr(1)<xr(2) && xr(1)>=t(1) && xr(2)<=t(end),'Invalid zoom range');
        fig = newFig(vis,[13 7.2]);
        layout = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
        ax = nexttile(layout,[2 1]); hold(ax,'on');
        drawTorque(ax,t,raw,oldSmooth,opt,tl,ref,C,W,F,xr,zoomPad,false);
        ax.XTickLabel=[];
        ax2 = nexttile(layout); styleAxes(ax2,F); hold(ax2,'on');
        im=t>=xr(1)&t<=xr(2);
        yyaxis(ax2,'left'); plot(ax2,t(im),q(im),'Color',C.pos,'LineWidth',2.1);
        ylabel(ax2,'Position [rad]','Color',C.pos,'FontSize',F.axis); ylim(ax2,padded(q(im),0.10,false));
        yyaxis(ax2,'right'); plot(ax2,t(im),w(im),'Color',C.vel,'LineWidth',1.9);
        ylabel(ax2,'Velocity [rad/s]','Color',C.vel,'FontSize',F.axis); ylim(ax2,padded(w(im),0.10,false));
        ax2.YAxis(1).Color=C.pos; ax2.YAxis(2).Color=C.vel;
        xlim(ax2,xr); xlabel(ax2,'Time [s]','FontSize',F.axis); linkaxes([ax ax2],'x');
        savePosterFigure(fig,outDir,saveSVGImages,names{k});
    end
end

%% Hexbin: identical bin grid and log-count scale for both estimators.
if makeHexbin
    titles={'Conventional Stribeck RFOB','Optimized LuGre RFOB'};
    names={'poster_hexbin_conventional_stribeck.svg','poster_hexbin_optimized_lugre.svg'};
    colors={C.str,C.opt}; y={rawI(valid),optI(valid)};
    Lmax=max(0.5,ceil(2*max(abs([R;y{1};y{2}])))/2); lims=[-Lmax Lmax];
    ramps={ [246 240 252;122 61 184;60 22 108]/255, ...
            [237 245 251;31 119 180;8 61 105]/255 };
    bins=cell(1,2); maxCount=1;
    for k=1:2
        bins{k}=hexCounts(R,y{k},lims,hexGridSize,hexMinCount);
        assert(bins{k}.total==numel(R),'Hexbin sample count mismatch');
        maxCount=max(maxCount,max(bins{k}.count));
        fprintf('Hexbin %s: %d samples, %d displayed bins, peak count %d\n', ...
            titles{k},bins{k}.total,numel(bins{k}.count),max(bins{k}.count));
    end
    if hexCombined
        fig=newFig(vis,[12 5.8]); lay=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
        for k=1:2
            ax=nexttile(lay); drawHexbin(ax,bins{k},titles{k},colors{k},ramps{k},lims,F,k,maxCount);
        end
        savePosterFigure(fig,outDir,saveSVGImages,'poster_hexbin_stribeck_vs_lugre.svg');
    end
    if hexIndividual
        for k=1:2
            fig=newFig(vis,[6 5.8]); ax=axes(fig);
            drawHexbin(ax,bins{k},titles{k},colors{k},ramps{k},lims,F,k,maxCount);
            savePosterFigure(fig,outDir,saveSVGImages,names{k});
        end
    end
end
%% Speed-binned estimation RMSE (identical raw speed and sensor times for all models).
if makeSpeedRMSE
    speedAbs = abs(interp1(t,w,tl(valid),'linear'));
    edges = speedEdges(:)';
    assert(numel(edges)>=2 && edges(1)==0 && all(diff(edges)>0) && isinf(edges(end)), ...
        'speedEdges must increase from 0 to Inf');
    speedLabels = cell(numel(edges)-1,1);
    Nbin = zeros(numel(speedLabels),1); refRMS = nan(size(Nbin));
    rmseBin = nan(numel(Nbin),3); % raw, LPF, optimized (same order as Y)
    for k=1:numel(Nbin)
        mask = speedAbs>=edges(k) & speedAbs<edges(k+1);
        Nbin(k) = nnz(mask);
        if isinf(edges(k+1))
            speedLabels{k} = sprintf('>= %g',edges(k));
        else
            speedLabels{k} = sprintf('%g-%g',edges(k),edges(k+1));
        end
        if Nbin(k)>0
            refRMS(k) = sqrt(mean(R(mask).^2));
            rmseBin(k,:) = sqrt(mean(E(mask,:).^2,1));
        end
    end
    assert(sum(Nbin)==numel(R),'Speed bin sample count mismatch');
    % Empty bins remain NaN (not zero). Percent improvement is undefined for zero baseline.
    reductionRaw = nan(size(Nbin)); reductionLPF = nan(size(Nbin));
    ix=rmseBin(:,1)>0; reductionRaw(ix)=100*(1-rmseBin(ix,3)./rmseBin(ix,1));
    ix=rmseBin(:,2)>0; reductionLPF(ix)=100*(1-rmseBin(ix,3)./rmseBin(ix,2));
    speedMetrics=table(edges(1:end-1)',edges(2:end)',speedLabels,Nbin,Nbin/numel(R),refRMS, ...
        rmseBin(:,1),rmseBin(:,2),rmseBin(:,3),reductionRaw,reductionLPF, ...
        'VariableNames',{'SpeedLow_rad_s','SpeedHigh_rad_s','SpeedBin','N','Fraction','ReferenceRMS_Nm', ...
        'StribeckRawRMSE_Nm','StribeckLPFRMSE_Nm','OptimizedRMSE_Nm','ReductionVsRaw_pct','ReductionVsLPF_pct'});
    disp(speedMetrics);
    writetable(speedMetrics,fullfile(outDir,'poster_q20_speed_error_metrics.csv'));
    % Solid purple / blue for the primary two-model comparison.
    fig=newFig(vis,[13 6.3]); ax=axes(fig);
    drawSpeedRMSE(ax,rmseBin,speedLabels,[1 3],C,F,oldLPF);
    savePosterFigure(fig,outDir,saveSVGImages,'poster_q20_speed_rmse.svg');
    if speedRMSEWithLPF
        fig=newFig(vis,[13 6.3]); ax=axes(fig);
        drawSpeedRMSE(ax,rmseBin,speedLabels,[1 2 3],C,F,oldLPF);
        savePosterFigure(fig,outDir,saveSVGImages,'poster_q20_speed_rmse_with_lpf.svg');
    end
end

%% Estimation-error PSD (Welch): use a uniform common clock, never FFT irregular timestamps.
if makeErrorPSD
    assert(FsPSD==Fs/2,'This implementation uses a 2:1 motor downsampling ratio.');
    % MATLAB resample applies an anti-alias FIR and compensates its group delay.
    % This processing is for spectral evaluation ONLY; speed RMSE remains native-label based.
    motorPSD = resample([raw oldSmooth opt],1,2);
    td = t(1)+(0:size(motorPSD,1)-1)'/FsPSD;
    tv = tl(valid);
    tStart = max(tv(1),td(1)); tStop = min(tv(end),td(end));
    tu = (ceil(tStart*FsPSD):floor(tStop*FsPSD))'/FsPSD;
    ru = interp1(tl,ref,tu,'linear');
    yu = interp1(td,motorPSD,tu,'linear');
    eu = ru-yu; % e = measured - estimated
    assert(all(isfinite(eu(:))),'Invalid common-clock error data');
    nwin=round(welchSeconds*FsPSD); nover=round(welchOverlap*nwin);
    [Perr,f,nSeg]=welchErrorPSD(eu,FsPSD,nwin,nover);
    fprintf('Error PSD: Fs=%g Hz, df=%g Hz, %d Welch segments\n',FsPSD,FsPSD/nwin,nSeg);
    writetable(table(f,Perr(:,1),Perr(:,2),Perr(:,3), ...
        'VariableNames',{'Frequency_Hz','StribeckRawErrorPSD','StribeckLPFErrorPSD','OptimizedErrorPSD'}), ...
        fullfile(outDir,'poster_q20_error_psd.csv'));
    fig=newFig(vis,[12 6.4]); ax=axes(fig);
    drawErrorPSD(ax,f,Perr,sensorLPF,C,F,oldLPF,errorPSDWithLPF,sensorLPF);
    savePosterFigure(fig,outDir,saveSVGImages,'poster_q20_error_psd_50Hz.svg');
    if errorPSDWide
        fig=newFig(vis,[12 6.4]); ax=axes(fig);
        drawErrorPSD(ax,f,Perr,FsPSD/2,C,F,oldLPF,errorPSDWithLPF,sensorLPF);
        savePosterFigure(fig,outDir,saveSVGImages,'poster_q20_error_psd_500Hz.svg');
    end
end

fprintf('FIG output folder: %s\n',outDir);
end

function y=lpfZeroPhase(x,fc,fs)
% Fourth-order Butterworth SOS; odd extension length 15 (SciPy default for order 4).
[z,p,k]=butter(4,fc/(fs/2),'low'); [sos,g]=zp2sos(z,p,k); sos(1,1:3)=g*sos(1,1:3);
x=x(:); n=15; assert(numel(x)>n,'Signal too short');
v=[2*x(1)-x(n+1:-1:2); x; 2*x(end)-x(end-1:-1:end-n)];
v=sosForward(sos,v); v=flipud(sosForward(sos,flipud(v))); y=v(n+1:end-n);
end
function x=sosForward(sos,x)
for i=1:size(sos,1)
    a=sos(i,4:6); b=sos(i,1:3); b=b/a(1); a=a/a(1);
    gain=sum(b)/sum(a); zi=[gain-b(1);b(3)-a(3)*gain];
    x=filter(b,a,x,zi*x(1));
end
end
function v=gradientSecondOrder(q,dt)
v=zeros(size(q)); v(2:end-1)=(q(3:end)-q(1:end-2))/(2*dt);
v(1)=(-3*q(1)+4*q(2)-q(3))/(2*dt); v(end)=(3*q(end)-4*q(end-1)+q(end-2))/(2*dt);
end
function fig=newFig(vis,wh)
fig=figure('Visible',vis,'Color','w','Units','inches','Position',[0.5 0.5 wh], ...
    'PaperPositionMode','auto','Renderer','painters','InvertHardcopy','off');
end
function styleAxes(ax,F)
set(ax,'FontName','Arial','FontSize',F.tick,'Box','off','LineWidth',1.3,'TickDir','out','Layer','top');
grid(ax,'on'); ax.GridAlpha=0.18;
end
function H=drawTorque(ax,t,raw,sm,opt,tl,r,C,W,F,xr,pad,symmetric)
styleAxes(ax,F); hold(ax,'on'); im=t>=xr(1)&t<=xr(2); il=tl>=xr(1)&tl<=xr(2);
% Raw first (= back), sensor second, dotted estimates on top.
h3=plot(ax,t(im),raw(im),'-','Color',C.raw,'LineWidth',W(3));
h1=plot(ax,tl(il),r(il),'-','Color',C.sensor,'LineWidth',W(1));
h2=plot(ax,t(im),opt(im),':','Color',C.opt,'LineWidth',W(2));
h4=plot(ax,t(im),sm(im),':','Color',C.str,'LineWidth',W(4));
H=[h1 h2 h3 h4]; xlim(ax,xr);
% Include actual extrema of ALL plotted series, not percentiles or LPF-only data.
ylim(ax,padded([raw(im);sm(im);opt(im);r(il)],pad,symmetric));
ylabel(ax,'Torque [Nm]','FontSize',F.axis);
end
function lim=padded(x,frac,symmetric)
x=x(isfinite(x)); assert(~isempty(x),'Empty plot interval');
if symmetric, a=max(max(abs(x)),1e-4); lim=[-a a]*(1+frac); else
    lo=min(x); hi=max(x); d=max(hi-lo,1e-4); lim=[lo-frac*d hi+frac*d];
end
end
function H=hexCounts(x,y,lims,nx,minCount)
% Match the Matplotlib hexbin geometry: two staggered rectangular lattices.
% Assign each sample to the closer center in the scaled hexagonal metric.
assert(nx>=2 && nx==floor(nx),'Invalid hexGridSize');
ny=floor(nx/sqrt(3)); nx1=nx+1; ny1=ny+1;
lo=lims(1); hi=lims(2); pad=1e-9*(hi-lo);
xmin=lo-pad; sx=(hi-lo+2*pad)/nx; sy=(hi-lo)/ny;
ix=(x(:)-xmin)/sx; iy=(y(:)-lo)/sy;
i1=round(ix); j1=round(iy); i2=floor(ix); j2=floor(iy);
d1=(ix-i1).^2+3*(iy-j1).^2;
d2=(ix-i2-.5).^2+3*(iy-j2-.5).^2;
a=d1<d2; b=~a;
assert(all(i1(a)>=0 & i1(a)<nx1 & j1(a)>=0 & j1(a)<ny1) && ...
       all(i2(b)>=0 & i2(b)<nx & j2(b)>=0 & j2(b)<ny),'Hexbin outside grid');
idx1=i1(a)*ny1+j1(a)+1; idx2=i2(b)*ny+j2(b)+1;
c1=accumarray(idx1,ones(size(idx1)),[nx1*ny1 1]);
c2=accumarray(idx2,ones(size(idx2)),[nx*ny 1]);
count=[c1;c2]; H.total=sum(count);
[I1,J1]=ndgrid(0:ny,0:nx); [I2,J2]=ndgrid(0:ny-1,0:nx-1);
cx=xmin+sx*[J1(:);J2(:)+.5]; cy=lo+sy*[I1(:);I2(:)+.5];
keep=count>=minCount & count>0;
H.cx=cx(keep); H.cy=cy(keep); H.count=count(keep);
H.dx=sx*[.5 .5 0 -.5 -.5 0]; H.dy=sy/3*[-.5 .5 1 .5 -.5 -1];
end
function drawHexbin(ax,H,ttl,color,ramp,lims,F,k,maxCount)
% Actual vector hexagon faces, not raster density images or square histogram bins.
hold(ax,'on');
X=H.dx(:)+H.cx(:)'; Y=H.dy(:)+H.cy(:)';
vertices=[X(:) Y(:)]; faces=reshape(1:numel(X),6,[])';
patch(ax,'Faces',faces,'Vertices',vertices,'FaceVertexCData',log10(H.count(:)), ...
    'FaceColor','flat','EdgeColor','none');
map=interp1([0 .5 1],ramp,linspace(0,1,256),'linear'); colormap(ax,map);
climMax=max(log10(maxCount),eps); caxis(ax,[0 climMax]);
plot(ax,lims,lims,'--','Color',[119 119 119]/255,'LineWidth',1.6);
axis(ax,'equal'); xlim(ax,lims); ylim(ax,lims);
ticks=ceil(lims(1)):floor(lims(2));
set(ax,'FontName','Arial','FontSize',F.hexTick,'Box','off','LineWidth',1.8, ...
    'XTick',ticks,'YTick',ticks,'Layer','top');
fw='normal'; if k==2, fw='bold'; end
title(ax,ttl,'Color',color,'FontSize',F.hexTitle,'FontWeight',fw);
xlabel(ax,'Measured torque [Nm]','FontSize',F.hexLabel);
ylabel(ax,'Estimated torque [Nm]','FontSize',F.hexLabel);
cb=colorbar(ax,'southoutside'); cb.FontSize=F.hexColorbar-1;
% The patch values are log10(count); label the colorbar with actual counts.
decades=0:floor(log10(maxCount)); cb.Ticks=decades;
cb.TickLabels=arrayfun(@(d)sprintf('%g',10^d),decades,'UniformOutput',false);
cb.Label.String='Samples per hexagon'; cb.Label.FontSize=F.hexColorbar;
end
function savePosterFigure(fig,folder,enabled,name)
[~,baseName]=fileparts(name);
savefig(fig,fullfile(folder,[baseName '.fig']));
if ~enabled, return; end
% Explicit vector content for all figures; retain compatibility with older MATLAB.
try
    exportgraphics(fig,fullfile(folder,name),'ContentType','vector');
catch
    % Older releases do not support SVG export through exportgraphics.
    print(fig,fullfile(folder,name),'-dsvg','-painters');
end
end

function drawSpeedRMSE(ax,rmseBin,labels,cols,C,F,oldLPF)
styleAxes(ax,F); hold(ax,'on');
b=bar(ax,1:numel(labels),rmseBin(:,cols),'grouped','BarWidth',0.84);
modelNames={'Stribeck-RFOB raw',sprintf('Stribeck-RFOB + %g Hz LPF',oldLPF),'Optimized RFOB'};
for k=1:numel(cols)
    switch cols(k)
        case 1
            if numel(cols)==2, color=C.str; else, color=0.55*C.str+0.45*[1 1 1]; end
            set(b(k),'FaceColor',color,'EdgeColor','none');
        case 2
            set(b(k),'FaceColor',[1 1 1],'EdgeColor',C.str,'LineWidth',2.0);
        case 3
            set(b(k),'FaceColor',C.opt,'EdgeColor','none');
    end
end
set(ax,'XTick',1:numel(labels),'XTickLabel',labels,'XGrid','off','YGrid','on', ...
    'TickLabelInterpreter','none','FontSize',min(F.tick,22));
xlim(ax,[0.5 numel(labels)+0.5]);
v=rmseBin(:,cols); v=v(isfinite(v));
if isempty(v), ymax=1; else, ymax=max(max(v),eps); end
% Leave room for a top-left legend without hiding bars.
ylim(ax,[0 1.28*ymax]);
xlabel(ax,'Absolute angular velocity [rad/s]','FontSize',F.axis);
ylabel(ax,'Estimation RMSE [Nm]','FontSize',F.axis);
legend(ax,b,modelNames(cols),'Location','northwest','FontSize',F.legend,'Box','off','AutoUpdate','off');
end

function [P,f,nSeg]=welchErrorPSD(x,fs,nwin,nover)
% One-sided Welch PSD: periodic Hann, per-segment mean removal, 50% overlap
% by default, arithmetic averaging, density scaling in Nm^2/Hz.
% Explicit implementation matches SciPy welch(..., detrend='constant').
assert(nwin>=2 && nwin<=size(x,1) && nover>=0 && nover<nwin,'Invalid Welch settings');
w=hann(nwin,'periodic'); scale=fs*sum(w.^2);
starts=1:(nwin-nover):(size(x,1)-nwin+1); nSeg=numel(starts);
nFreq=floor(nwin/2)+1; P=zeros(nFreq,size(x,2));
for j=starts
    seg=x(j:j+nwin-1,:); seg=seg-mean(seg,1);
    X=fft(seg.*w,nwin,1); P=P+abs(X(1:nFreq,:)).^2/scale;
end
P=P/nSeg;
if mod(nwin,2)==0, P(2:end-1,:)=2*P(2:end-1,:); else, P(2:end,:)=2*P(2:end,:); end
f=(0:nFreq-1)'*fs/nwin;
end

function drawErrorPSD(ax,f,P,fmax,C,F,oldLPF,withLPF,refCutoff)
styleAxes(ax,F); hold(ax,'on');
set(ax,'XScale','log','YScale','log','XMinorGrid','off','YMinorGrid','on','MinorGridAlpha',0.12);
mask=f>0 & f<=fmax; assert(any(mask),'No PSD bins in plotting range');
% Do not plot exact zeros on a logarithmic axis.
v=P(mask,:); v(v<=0)=NaN; ff=f(mask);
h1=plot(ax,ff,v(:,1),'-','Color',C.str,'LineWidth',3.4);
if withLPF
    h2=plot(ax,ff,v(:,2),':','Color',C.str,'LineWidth',3.4);
end
h3=plot(ax,ff,v(:,3),'-','Color',C.opt,'LineWidth',3.4);
xlim(ax,[ff(1) fmax]);
if fmax<=50, ticks=[0.25 0.5 1 2 5 10 20 50]; else, ticks=[0.25 1 5 10 50 100 500]; end
ticks=ticks(ticks>=ff(1)&ticks<=fmax);
if ~isempty(ticks), set(ax,'XTick',ticks,'XTickLabel',arrayfun(@(x)sprintf('%g',x),ticks,'UniformOutput',false)); end
xlabel(ax,'Frequency [Hz]','FontSize',F.axis);
ylabel(ax,'Estimation error PSD [Nm^2/Hz]','FontSize',F.axis,'Interpreter','tex');
if withLPF
    legend(ax,[h1 h2 h3],{'Stribeck-RFOB raw',sprintf('Stribeck-RFOB + %g Hz LPF',oldLPF),'Optimized RFOB'}, ...
        'Location','northeast','FontSize',F.legend,'Box','off','AutoUpdate','off');
else
    legend(ax,[h1 h3],{'Stribeck-RFOB','Optimized RFOB'}, ...
        'Location','northeast','FontSize',F.legend,'Box','off','AutoUpdate','off');
end
if fmax>refCutoff
    % Above sensor reference LPF cutoff, interpret primarily as estimator output content.
    xline(ax,refCutoff,':','Color',[.45 .45 .45],'LineWidth',1.5,'HandleVisibility','off');
end
end
