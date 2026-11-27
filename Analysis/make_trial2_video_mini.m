%% Create a smaller copy without changing the original animation.
source = fullfile('C:\0Telepalpation_control\data_sync', ...
    '20261126_180951_088579','matlab_analysis_animated','synchronized_animation.mp4');
[folder,name] = fileparts(source);
destination = fullfile(folder,[name '_mini.mp4']);
reader = VideoReader(source);
frameStride = 2; % 30 -> 15 FPS, retaining the original playback speed
writer = VideoWriter(destination,'MPEG-4');
writer.FrameRate = reader.FrameRate/frameStride;
writer.Quality = 60;
open(writer);
cleanup = onCleanup(@()close(writer));
frameIndex = 0;
while hasFrame(reader)
    frame = readFrame(reader);
    if mod(frameIndex,frameStride)==0
        writeVideo(writer,frame);
    end
    frameIndex = frameIndex+1;
end
clear cleanup;
original = dir(source); mini = dir(destination);
check = VideoReader(destination);
fprintf('Original: %.3f MB\nMini: %.3f MB (%.1f%% smaller), %.1f FPS, %.3f s\n%s\n', ...
    original.bytes/1e6,mini.bytes/1e6,100*(1-mini.bytes/original.bytes), ...
    check.FrameRate,check.Duration,destination);
