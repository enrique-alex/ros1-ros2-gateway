function envInfo = setup_ros2_env(varargin)
%SETUP_ROS2_ENV Configure l'environnement ROS 2 Jazzy (Fast DDS 2.14.5) sous MATLAB R2026b.
%
%   envInfo = setup_ros2_env('Mode', 'local')
%   envInfo = setup_ros2_env('Mode', 'rpi', 'RpiIP', '192.168.10.2', 'LocalIP', '192.168.10.10')
%
%   IMPORTANT : Appeler cette fonction AVANT de créer le premier ros2node.
%   MATLAB R2026b embarque Fast-DDS 2.14.5 (fastrtps-2.14.dll) qui lit la variable
%   FASTRTPS_DEFAULT_PROFILES_FILE (et NON FASTDDS_DEFAULT_PROFILES_FILE).

    p = inputParser;
    addParameter(p, 'Mode', 'local', @(x) any(validatestring(x, {'local', 'rpi'})));
    addParameter(p, 'DomainID', 42, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 0 && x <= 101 && floor(x) == x);
    addParameter(p, 'RMW', 'rmw_fastrtps_cpp', @(x) (ischar(x) || isstring(x)) && strlength(string(x)) > 0);
    addParameter(p, 'RpiIP', '192.168.10.2', @(x) isValidIpv4(x));
    addParameter(p, 'LocalIP', '192.168.10.10', @(x) isValidIpv4(x));
    parse(p, varargin{:});

    mode = char(validatestring(p.Results.Mode, {'local', 'rpi'}));
    domainId = double(p.Results.DomainID);
    rmw = char(p.Results.RMW);
    rpiIP = char(strtrim(string(p.Results.RpiIP)));
    localIP = char(strtrim(string(p.Results.LocalIP)));

    cfgDir = fileparts(mfilename('fullpath'));
    templateXml = fullfile(cfgDir, 'fastdds_windows.xml');

    if strcmp(mode, 'local')
        % Mode 100 % local (loopback uniquement — immunisé contre multi-NIC & pare-feu)
        xmlPath = fullfile(tempdir, sprintf('fastdds_matlab_local_d%d.xml', domainId));
        xmlContent = buildFastDdsXml({'127.0.0.1'}, {'127.0.0.1'});
        writeTextFile(xmlPath, xmlContent);
    else
        % Mode Raspberry Pi 4 (Unicast UDPv4 sur interface Ethernet dédiée)
        if strcmp(localIP, '192.168.10.10') && strcmp(rpiIP, '192.168.10.2') && isfile(templateXml)
            xmlPath = templateXml;
        else
            wlAddrs = unique({'127.0.0.1', localIP}, 'stable');
            peerAddrs = unique({'127.0.0.1', rpiIP}, 'stable');
            xmlPath = fullfile(tempdir, sprintf('fastdds_matlab_rpi_d%d.xml', domainId));
            xmlContent = buildFastDdsXml(wlAddrs, peerAddrs);
            writeTextFile(xmlPath, xmlContent);
        end
    end

    setenv('ROS_DOMAIN_ID', num2str(domainId));
    setenv('RMW_IMPLEMENTATION', rmw);
    setenv('FASTRTPS_DEFAULT_PROFILES_FILE', xmlPath);
    % Par précaution si un outil externe utilise Fast DDS 3.x, on aligne aussi cette variable
    setenv('FASTDDS_DEFAULT_PROFILES_FILE', xmlPath);

    envInfo = struct( ...
        'Mode', mode, ...
        'DomainID', domainId, ...
        'RMW', rmw, ...
        'LocalIP', localIP, ...
        'RpiIP', rpiIP, ...
        'FastDdsProfileXml', xmlPath, ...
        'HasRoboticsSystemToolbox', logical(exist('importrobot', 'file') == 2 || exist('importrobot', 'file') == 6));

    fprintf('[setup_ros2_env] Mode=%s | ROS_DOMAIN_ID=%d | RMW=%s\n', mode, domainId, rmw);
    fprintf('[setup_ros2_env] FASTRTPS_DEFAULT_PROFILES_FILE=%s\n', xmlPath);
    if ~envInfo.HasRoboticsSystemToolbox
        fprintf('[setup_ros2_env] Info : Robotics System Toolbox absente -> fallback cinématique 3D pur MATLAB actif.\n');
    end
end

function tf = isValidIpv4(val)
    tf = false;
    if ~(ischar(val) || (isstring(val) && isscalar(val)))
        return;
    end
    s = char(strtrim(string(val)));
    toks = regexp(s, '^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$', 'tokens', 'once');
    if isempty(toks)
        return;
    end
    octets = str2double(toks);
    tf = all(~isnan(octets) & octets >= 0 & octets <= 255);
end

function xmlText = buildFastDdsXml(whitelistAddrs, peerAddrs)
    wlLines = cellfun(@(a) sprintf('                <address>%s</address>', a), whitelistAddrs, 'UniformOutput', false);
    peerLines = cellfun(@(a) sprintf( ...
        '                    <locator>\n                        <udpv4>\n                            <address>%s</address>\n                        </udpv4>\n                    </locator>', a), ...
        peerAddrs, 'UniformOutput', false);

    xmlText = sprintf([ ...
        '<?xml version="1.0" encoding="UTF-8" ?>\n' ...
        '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">\n' ...
        '    <transport_descriptors>\n' ...
        '        <transport_descriptor>\n' ...
        '            <transport_id>win_udp_unicast</transport_id>\n' ...
        '            <type>UDPv4</type>\n' ...
        '            <interfaceWhiteList>\n%s\n' ...
        '            </interfaceWhiteList>\n' ...
        '        </transport_descriptor>\n' ...
        '    </transport_descriptors>\n' ...
        '    <participant profile_name="matlab_windows_participant" is_default_profile="true">\n' ...
        '        <rtps>\n' ...
        '            <userTransports>\n' ...
        '                <transport_id>win_udp_unicast</transport_id>\n' ...
        '            </userTransports>\n' ...
        '            <useBuiltinTransports>false</useBuiltinTransports>\n' ...
        '            <builtin>\n' ...
        '                <discovery_config>\n' ...
        '                    <discoveryProtocol>SIMPLE</discoveryProtocol>\n' ...
        '                    <leaseDuration><sec>6</sec></leaseDuration>\n' ...
        '                    <leaseAnnouncement><sec>2</sec></leaseAnnouncement>\n' ...
        '                </discovery_config>\n' ...
        '                <initialPeersList>\n%s\n' ...
        '                </initialPeersList>\n' ...
        '            </builtin>\n' ...
        '        </rtps>\n' ...
        '    </participant>\n' ...
        '</profiles>\n'], strjoin(wlLines, '\n'), strjoin(peerLines, '\n'));
end

function writeTextFile(filePath, textContent)
    fid = fopen(filePath, 'w', 'n', 'UTF-8');
    if fid < 0
        error('setup_ros2_env:WriteFailed', 'Impossible d''écrire le profil XML : %s', filePath);
    end
    cleaner = onCleanup(@() fclose(fid)); %#ok<NASGU>
    fwrite(fid, textContent, 'char');
end
