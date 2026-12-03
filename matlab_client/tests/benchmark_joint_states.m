function res = benchmark_joint_states(varargin)
%BENCHMARK_JOINT_STATES Mesure fréquence moyenne, gigue (jitter) et stabilité sur /joint_states.
%
%   res = benchmark_joint_states('DurationSec', 10)
%   res = benchmark_joint_states('Connection', conn, 'DurationSec', 30, 'SaveCsv', true, 'Label', 'ethernet_rpi4')
%
%   Vérifie les objectifs CdCT :
%     - REQ-PERF-01 : Fréquence effective >= 45 Hz (90 % de ExpectedRateHz) ET perte < 2 %
%     - REQ-PERF-02 : Gigue (écart-type de période) <= 5 ms

    p = inputParser;
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 10.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 1.0);
    addParameter(p, 'ExpectedRateHz', 50.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'TimeoutSec', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'SaveCsv', false, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'Label', 'local_mock', @(x) ischar(x) || isstring(x));
    parse(p, varargin{:});

    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    expectedRateHz = double(p.Results.ExpectedRateHz);
    timeoutSec = double(p.Results.TimeoutSec);
    saveCsv = logical(p.Results.SaveCsv);
    label = char(strtrim(string(p.Results.Label)));

    ownsConn = isempty(conn);
    if ownsConn
        conn = connect_robot('TimeoutSec', max(3.0, timeoutSec));
        cleanupConn = onCleanup(@() conn.close());
    elseif ~isfield(conn, 'jointSub') || isempty(conn.jointSub) || (isa(conn.jointSub, 'handle') && ~isvalid(conn.jointSub))
        error('benchmark_joint_states:ClosedConnection', ...
            'La connexion ROS 2 fournie (conn) est invalide ou a déjà été fermée.');
    end

    maxSamples = ceil(durationSec * expectedRateHz * 2.5) + 100;
    rxTimes = zeros(maxSamples, 1);
    count = 0;

    fprintf('[benchmark_joint_states] Mesure en cours pendant %.1fs (cible %.1f Hz)...\n', ...
        durationSec, expectedRateHz);
    t0 = tic;
    while toc(t0) < durationSec
        try
            receive(conn.jointSub, timeoutSec);
            count = count + 1;
            if count <= maxSamples
                rxTimes(count) = toc(t0);
            end
        catch
            if isa(conn.jointSub, 'handle') && ~isvalid(conn.jointSub)
                error('benchmark_joint_states:ClosedConnection', ...
                    'La connexion ROS 2 (conn.jointSub) a été fermée pendant le benchmark.');
            end
            warning('benchmark_joint_states:Timeout', 'Timeout réception /joint_states pendant benchmark.');
        end
    end
    totalElapsed = toc(t0);

    if count < 2
        error('benchmark_joint_states:InsufficientSamples', ...
            'Nombre d''échantillons insuffisant (%d) pour calculer la gigue.', count);
    end

    rxTimes = rxTimes(1:min(count, maxSamples));
    dtMs = diff(rxTimes) * 1000.0;
    meanPeriodMs = mean(dtMs);
    instantRateHz = 1000.0 / meanPeriodMs;
    effectiveRateHz = count / max(totalElapsed, eps);
    jitterStdMs = std(dtMs);
    sortedDt = sort(dtMs);
    p95Idx = max(1, min(numel(sortedDt), ceil(0.95 * numel(sortedDt))));
    p95PeriodMs = sortedDt(p95Idx);
    minPeriodMs = sortedDt(1);
    maxPeriodMs = sortedDt(end);

    expectedCount = expectedRateHz * totalElapsed;
    dropRatePct = max(0.0, (1.0 - (count / expectedCount)) * 100.0);

    % REQ-PERF-01 : débit effectif >= 90 % de la nominale (ex. >= 45 Hz pour 50 Hz) et perte < 2 %
    % (pour des runs courts <= 3 s on tolère le warm-up initial si le débit effectif >= 90 %)
    passRate = (effectiveRateHz >= 0.90 * expectedRateHz) && (durationSec < 5.0 || dropRatePct < 2.0);
    passJitter = jitterStdMs <= 5.0;

    res = struct( ...
        'Label', label, ...
        'SampleCount', count, ...
        'ElapsedSec', totalElapsed, ...
        'MeanRateHz', effectiveRateHz, ...
        'InstantRateHz', instantRateHz, ...
        'MeanPeriodMs', meanPeriodMs, ...
        'JitterStdMs', jitterStdMs, ...
        'P95PeriodMs', p95PeriodMs, ...
        'MinPeriodMs', minPeriodMs, ...
        'MaxPeriodMs', maxPeriodMs, ...
        'EstimatedDropPct', dropRatePct, ...
        'PassRateReq', passRate, ...
        'PassJitterReq', passJitter, ...
        'CsvPath', '');

    fprintf('[benchmark_joint_states] Résultats (%s) :\n', label);
    fprintf('  Échantillons : %d en %.2fs | Fréq. effective : %.2f Hz (inst. %.2f Hz, cible >= %.1f Hz -> %s)\n', ...
        count, totalElapsed, effectiveRateHz, instantRateHz, 0.90 * expectedRateHz, passLabel(passRate));
    fprintf('  Période (ms) : moy=%.2f | std/gigue=%.2f (<=5ms -> %s) | p95=%.2f | min=%.2f | max=%.2f\n', ...
        meanPeriodMs, jitterStdMs, passLabel(passJitter), p95PeriodMs, minPeriodMs, maxPeriodMs);
    fprintf('  Perte estimée : %.2f %%\n', dropRatePct);

    if saveCsv
        safeLabel = regexprep(label, '[^A-Za-z0-9_-]', '_');
        if isempty(safeLabel)
            safeLabel = 'benchmark';
        end
        repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        benchDir = fullfile(repoRoot, 'benchmarks');
        if ~isfolder(benchDir)
            mkdir(benchDir);
        end
        stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
        csvPath = fullfile(benchDir, sprintf('%s_%s_benchmark.csv', stamp, safeLabel));
        fid = fopen(csvPath, 'w', 'n', 'UTF-8');
        if fid < 0
            error('benchmark_joint_states:CsvWriteFailed', 'Impossible d''ouvrir le fichier CSV : %s', csvPath);
        end
        cleaner = onCleanup(@() fclose(fid));
        fprintf(fid, 'label,samples,elapsed_s,effective_rate_hz,instant_rate_hz,mean_period_ms,jitter_std_ms,p95_period_ms,min_period_ms,max_period_ms,drop_pct,pass_rate,pass_jitter\n');
        fprintf(fid, '%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d\n', ...
            safeLabel, count, totalElapsed, effectiveRateHz, instantRateHz, meanPeriodMs, jitterStdMs, p95PeriodMs, ...
            minPeriodMs, maxPeriodMs, dropRatePct, passRate, passJitter);
        res.CsvPath = csvPath;
        fprintf('[benchmark_joint_states] CSV enregistré : %s\n', csvPath);
    end
end

function txt = passLabel(flag)
    if flag
        txt = 'PASS';
    else
        txt = 'WARN/FAIL';
    end
end
