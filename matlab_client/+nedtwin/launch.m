function app = launch(varargin)
%LAUNCH Lance le jumeau numérique industriel « NedTwin » (ROS 1 <-> ROS 2).
%
%   app = nedtwin.launch()
%   app = nedtwin.launch('Mode', 'mock', 'Model', 'ned')
%   app = nedtwin.launch('Mode', 'live', 'Model', 'ned2', 'RpiIP', '192.168.10.2')
%   app = nedtwin.launch('Mode', 'replay', 'ReplayFile', 'ma_session.mat')

    srcDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'src');
    cfgDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'config');
    if isfolder(srcDir), addpath(srcDir); end
    if isfolder(cfgDir), addpath(cfgDir); end

    app = nedtwin.App(varargin{:});
end
