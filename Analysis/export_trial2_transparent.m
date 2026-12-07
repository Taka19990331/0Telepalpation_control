%% Save separate FIG copies: white axes, no figure background.
folder = 'C:\0Telepalpation_control\data_sync\20261126_180951_088579\matlab_analysis_animated';
names = {'force_waveforms','representative_posture','bar_LPF_RMS'};
for k = 1:numel(names)
    fig = openfig(fullfile(folder,[names{k} '.fig']),'invisible');
    set(fig,'Color','none','InvertHardcopy','off');
    set(findall(fig,'Type','axes'),'Color','white');
    destination = fullfile(folder,[names{k} '_transparent.fig']);
    savefig(fig,destination);
    close(fig);
    fprintf('Saved: %s\n',destination);
end
