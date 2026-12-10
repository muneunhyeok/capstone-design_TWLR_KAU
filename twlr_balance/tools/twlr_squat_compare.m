% twlr_squat_compare.m — 스쿼트 "삐걱" 개선 전후 비교
%
%   전 : 15:23 로그 (v5.6, KD 2, 힙 마찰·중력 보상 좌우 같게)
%   후 : 16:18 로그 (v5.7, 힙 보상 좌우 따로 + 실행 중 KD 2 / 3.5 / 4 / 5 로 바꿔 가며 스쿼트)
%
%   그림 6칸
%     ① 속도 떨림 RMS (삐걱 크기)      ② 좌우 차이 (지그재그)      ③ 멈칫 비율
%     ④ 속도 떨림 시간 그래프 (전 vs 후)  ⑤ 좌우 차이 시간 그래프      ⑥ 속도 떨림 FFT
%   명령창에 개선율 표도 찍힘. 그림은 <후 로그>_compare.png 로 저장
%
%   Signal Processing Toolbox 필요 없음. R2020b 이상.
%   2026-11-26  TWLR 캡스톤

clear; clc; close all;

%% ---------------- 설정 ----------------
DIR       = fullfile(getenv('USERPROFILE'), 'Downloads', 'twlr_logs');
FILE_OLD  = fullfile(DIR, 'tbal_20261126_152330.csv');   % 전
FILE_NEW  = fullfile(DIR, 'tbal_20261126_161807.csv');   % 후
OLD_RANGE = [48.8 82];          % 전 로그의 스쿼트 구간 [s] ([] = 자동: 제일 긴 스쿼트)
HIP_REF   = [45.5 99.7];        % config.py HIP_REF_DEG
FS        = 100;                % 다시 샘플링 [Hz]
SMOOTH_S  = 0.05;               % 속도 이동평균 [s]
STUCK_VEL = 0.3;                % 이 속도 [deg/s] 아래면 멈춤
MOVE_VEL  = 1.0;                % 명령 속도가 이보다 크면 움직이는 중
SETTLE    = 2.0;                % KD 바꾼 뒤 버리는 시간 [s]
MIN_LEN   = 8.0;                % 이보다 짧은 구간은 안 셈 [s] (스쿼트 한 왕복 8 s)
WIN       = 16;                 % ④⑤ 시간 그래프 보여줄 길이 [s] (= 2 왕복)

if ~isfile(FILE_OLD), [f, p] = uigetfile('*.csv', '전 로그 (15:23)'); FILE_OLD = fullfile(p, f); end
if ~isfile(FILE_NEW), [f, p] = uigetfile('*.csv', '후 로그 (16:18)'); FILE_NEW = fullfile(p, f); end

%% ---------------- 전 ----------------
[tO, TO] = loadLog(FILE_OLD);
if isempty(OLD_RANGE), OLD_RANGE = longestSquat(tO, TO); end
S = struct('name', {}, 'kd', {}, 'a', {}, 'b', {}, 'file', {});
S(1) = struct('name', '전 (KD 2, 옛 보상)', 'kd', 2, 'a', OLD_RANGE(1), 'b', OLD_RANGE(2), 'file', 1);

%% ---------------- 후 : KD 바뀐 구간 찾기 ----------------
[tN, TN] = loadLog(FILE_NEW);
if ~ismember('hip_kd', TN.Properties.VariableNames)
    error('후 로그에 hip_kd 열이 없음 (v5.7 로그가 맞는지 확인)');
end
sq  = (TN.seq == 3) & (TN.bal_mode == 1);
key = round(TN.hip_kp * 10) * 1000 + round(TN.hip_kd * 100);
gid = cumsum([true; diff(key) ~= 0 | diff(sq) ~= 0]);
for g = 1 : gid(end)
    ii = find(gid == g);
    if ~sq(ii(1)), continue; end
    a = tN(ii(1)) + SETTLE; b = tN(ii(end)) - 0.5;
    if b - a < MIN_LEN, continue; end
    kd = round(TN.hip_kd(ii(1)) * 10) / 10;
    S(end+1) = struct('name', sprintf('후 KD %.1f', kd), 'kd', kd, 'a', a, 'b', b, 'file', 2); %#ok<SAGROW>
end

%% ---------------- 구간마다 계산 → 같은 KD 는 평균 ----------------
for k = 1 : numel(S)
    if S(k).file == 1, [t, T] = deal(tO, TO); else, [t, T] = deal(tN, TN); end
    D(k) = calc(t, T, S(k).a, S(k).b, HIP_REF, FS, SMOOTH_S, STUCK_VEL, MOVE_VEL); %#ok<SAGROW>
end
names = unique({S.name}, 'stable');
% 순서: 전, 후 KD 작은 것부터
kds = cellfun(@(n) S(find(strcmp({S.name}, n), 1)).kd + 100 * startsWith(n, '후'), names);
[~, o] = sort(kds); names = names(o);
fld = {'ripL','ripR','stL','stR','dRms','dMax','eL','eR','pkF','pkA'};
for i = 1 : numel(names)
    idx = strcmp({S.name}, names{i});
    for f = fld, M(i).(f{1}) = mean([D(idx).(f{1})]); end %#ok<SAGROW>
    M(i).n = sum(idx);
end

%% ---------------- 표 ----------------
fprintf('\n전: %s (%.1f~%.1f s)\n후: %s\n\n', FILE_OLD, OLD_RANGE, FILE_NEW);
fprintf('%-20s | 떨림RMS L/R [deg/s] | 멈칫 L/R [%%] | 좌우차 RMS/최대 [deg] | 떨림 봉우리\n', '');
for i = 1 : numel(names)
    m = M(i);
    fprintf('%-20s |    %4.2f / %4.2f      |  %3.0f / %3.0f   |     %4.2f / %4.2f      | %.1f Hz, %.2f\n', ...
        sprintf('%s (%d)', names{i}, m.n), m.ripL, m.ripR, m.stL, m.stR, m.dRms, m.dMax, m.pkF, m.pkA);
end
[~, best] = min(arrayfun(@(m) (m.ripL + m.ripR) / 2, M));
pc = @(o, n) 100 * (n - o) / o;
r0 = (M(1).ripL + M(1).ripR) / 2; r1 = (M(best).ripL + M(best).ripR) / 2;
fprintf('\n=> 전 → %s\n', names{best});
fprintf('   삐걱(속도 떨림 RMS)   %.2f → %.2f deg/s  (%+.0f%%)\n', r0, r1, pc(r0, r1));
fprintf('   떨림 봉우리 크기      %.2f → %.2f        (%+.0f%%)\n', M(1).pkA, M(best).pkA, pc(M(1).pkA, M(best).pkA));
fprintf('   지그재그(좌우차 RMS)  %.2f → %.2f deg    (%+.0f%%)\n', M(1).dRms, M(best).dRms, pc(M(1).dRms, M(best).dRms));
fprintf('   지그재그(좌우차 최대) %.2f → %.2f deg    (%+.0f%%)\n\n', M(1).dMax, M(best).dMax, pc(M(1).dMax, M(best).dMax));

%% ---------------- 그림 ----------------
cL = [0.16 0.47 0.84]; cR = [0.92 0.41 0.20]; cOld = [0.55 0.55 0.55]; cNew = [0.10 0.62 0.45];
fig = figure('Name', '스쿼트 개선 전후', 'Color', 'w', 'Position', [40 40 1400 860]);
tl  = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('스쿼트 "삐걱" 개선 전후   (전 15:23 KD 2 → %s,  삐걱 %+.0f%%, 지그재그 %+.0f%%)', ...
      names{best}, pc(r0, r1), pc(M(1).dRms, M(best).dRms)), 'FontWeight', 'bold');
x = categorical(names, names);

% ① 떨림
nexttile; b = bar(x, [[M.ripL]' [M.ripR]']); b(1).FaceColor = cL; b(2).FaceColor = cR; grid on;
ylabel('[deg/s]'); legend({'왼쪽', '오른쪽'}, 'Location', 'northeast');
title('① 속도 떨림 RMS = 삐걱 크기 (낮을수록 좋음)');
% ② 좌우 차이
nexttile; b = bar(x, [[M.dRms]' [M.dMax]']); b(1).FaceColor = [0.45 0.25 0.65]; b(2).FaceColor = [0.78 0.66 0.88]; grid on;
ylabel('[deg]'); legend({'RMS', '최대'}, 'Location', 'northeast');
title('② 좌우 다리 차이 = 지그재그 (낮을수록 좋음)');
% ③ 멈칫
nexttile; b = bar(x, [[M.stL]' [M.stR]']); b(1).FaceColor = cL; b(2).FaceColor = cR; grid on;
ylabel('[%]'); legend({'왼쪽', '오른쪽'}, 'Location', 'northeast');
title('③ 움직이라는데 멈춰 있던 비율');

% ④⑤⑥ 전 vs 제일 좋은 설정 (첫 구간)
kb = find(strcmp({S.name}, names{best}), 1);
[oA, oB] = deal(S(1).a, min(S(1).b, S(1).a + WIN));
[nA, nB] = deal(S(kb).a, min(S(kb).b, S(kb).a + WIN));
Wo = calc(tO, TO, oA, oB, HIP_REF, FS, SMOOTH_S, STUCK_VEL, MOVE_VEL);
Wn = calc(tN, TN, nA, nB, HIP_REF, FS, SMOOTH_S, STUCK_VEL, MOVE_VEL);

nexttile; hold on; grid on;
plot(Wo.tu - oA, Wo.rip, '-', 'Color', cOld, 'LineWidth', 1.0);
plot(Wn.tu - nA, Wn.rip, '-', 'Color', cNew, 'LineWidth', 1.3);
yline(0, 'k:'); xlim([0 WIN]); xlabel('구간 시작부터 [s]'); ylabel('실제 - 명령 속도 [deg/s]');
legend({'전 (KD 2)', ['후 ' names{best}(3:end)]}, 'Location', 'northeast');
title('④ 속도 떨림 (좌우 평균) — 납작할수록 매끄러움');

nexttile; hold on; grid on;
plot(Wo.tu - oA, Wo.d, '-', 'Color', cOld, 'LineWidth', 1.0);
plot(Wn.tu - nA, Wn.d, '-', 'Color', cNew, 'LineWidth', 1.3);
yline(0, 'k:'); xlim([0 WIN]); xlabel('구간 시작부터 [s]'); ylabel('왼쪽 - 오른쪽 [deg] (평균 뺌)');
legend({'전', '후'}, 'Location', 'northeast');
title('⑤ 좌우 다리 차이 — 0 에 붙을수록 지그재그 없음');

nexttile; hold on; grid on;
[f0, A0] = ampSpec(D(1).rip, FS); plot(f0, A0, '-', 'Color', cOld, 'LineWidth', 1.3);
leg = {'전 (KD 2)'}; cm = lines(numel(names));
for i = 2 : numel(names)
    k = find(strcmp({S.name}, names{i}), 1);
    [f1, A1] = ampSpec(D(k).rip, FS);
    lw = 1.0 + 0.8 * (i == best);
    plot(f1, A1, '-', 'Color', cm(i, :), 'LineWidth', lw); leg{end+1} = names{i}; %#ok<SAGROW>
end
xlim([0 8]); xlabel('주파수 [Hz]'); ylabel('떨림 크기 [deg/s]'); legend(leg, 'Location', 'northeast');
title('⑥ 속도 떨림 FFT — 2~3 Hz 봉우리 = 1초에 2~3번 삐걱');

[pth, nm] = fileparts(FILE_NEW);
out = fullfile(pth, [nm '_compare.png']);
exportgraphics(fig, out, 'Resolution', 130);
fprintf('그림 저장: %s\n', out);

%% ---------------- 함수 ----------------
function [t, T] = loadLog(file)
    opts = detectImportOptions(file, 'VariableNamingRule', 'preserve');
    T = readtable(file, opts);
    t = T.t_pc - T.t_pc(1);
    [t, iu] = unique(t); T = T(iu, :);
end

function r = longestSquat(t, T)
    sq = (T.seq == 3) & (T.bal_mode == 1);
    d = diff([0; sq; 0]); st = find(d == 1); en = find(d == -1) - 1;
    [~, k] = max(en - st); r = [t(st(k)) + 0.5, t(en(k)) - 0.5];
end

function m = calc(t, T, a, b, ref, fs, smS, stuckV, moveV)
    tu = (a : 1/fs : b)'; I = @(x) interp1(t, x, tu, 'linear');
    qc = I(T.q_cmd); qL = I(T.hip_abs_L) - ref(1); qR = I(T.hip_abs_R) - ref(2);
    n  = max(1, round(smS * fs));
    vc = movmean(gradient(qc, 1/fs), max(1, round(0.1 * fs)));
    vL = movmean(gradient(qL, 1/fs), n); vR = movmean(gradient(qR, 1/fs), n);
    mov = abs(vc) > moveV;
    m.tu = tu;
    m.rip = 0.5 * ((vL - vc) + (vR - vc));
    m.ripL = rmsv(vL(mov) - vc(mov)); m.ripR = rmsv(vR(mov) - vc(mov));
    m.stL = 100 * mean(abs(vL(mov)) < stuckV); m.stR = 100 * mean(abs(vR(mov)) < stuckV);
    m.eL = rmsv(qL - qc); m.eR = rmsv(qR - qc);
    d = qL - qR; m.d = d - mean(d); m.dRms = rmsv(m.d); m.dMax = max(abs(m.d));
    [f, A] = ampSpec(m.rip, fs); bd = f > 0.5 & f < 20; fb = f(bd); Ab = A(bd);
    [m.pkA, k] = max(Ab); m.pkF = fb(k);
end

function [f, A] = ampSpec(x, fs)
    % Welch (4 s Hann 창, 50% 겹침) 진폭 스펙트럼
    x = x(:) - mean(x);
    n = min(numel(x), round(4 * fs));
    w = 0.5 - 0.5 * cos(2 * pi * (0:n-1)' / (n - 1)); step = floor(n / 2); acc = 0; k = 0;
    for s = 1 : step : numel(x) - n + 1
        seg = detrend(x(s : s + n - 1));
        X = abs(fft(seg .* w)) * 2 / sum(w);
        acc = acc + X.^2; k = k + 1;
    end
    A = sqrt(acc / k); A = A(1 : floor(n / 2) + 1);
    f = (0 : floor(n / 2))' * fs / n;
end

function r = rmsv(x)
    x = x(:); x = x(~isnan(x)); r = sqrt(mean(x.^2));
end
