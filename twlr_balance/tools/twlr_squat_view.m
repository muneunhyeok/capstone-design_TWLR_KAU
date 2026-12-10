% twlr_squat_view.m — 스쿼트 중 힙(다리) 추종 "삐걱" 보기
%
% 무엇을 보나
%   1) 다리 목표(q_cmd) vs 실제 왼쪽/오른쪽 다리 각도      → 계단처럼 멈칫하는지
%   2) 목표 대비 오차 (왼쪽, 오른쪽) + 좌우 차이           → 좌우가 따로 노는지 (지그재그)
%   3) 명령 속도 vs 실제 속도 (+ 멈칫 구간 표시)           → 빨랐다 느렸다 (삐걱)
%   4) 힙 토크 vs 마찰 보상 크기                           → 마찰에 걸렸다 툭 풀리는지
%   5) 속도 떨림의 FFT                                     → 삐걱이 1초에 몇 번인지
%   + (v5.7 로그) 스쿼트 중에 7 / 8 키로 힙 KP/KD 를 바꿨으면 → 설정별 비교 표 + 막대그래프 (그림 2)
%
% 사용
%   - 아래 '설정' 에서 FILE 을 로그 경로로 바꾸거나, 비워 두면 파일 고르는 창이 뜸
%   - T_RANGE = [] 이면 사인 스쿼트(s) 구간을 자동으로 찾음. 직접 정하려면 [48 82] 처럼 [초]
%   - 로그: Khadas ~/logs/tbal_*.csv  (v5.2 이후 열 이름 기준: hip_abs_L, q_cmd, seq ...)
%
% 2026-11-26  TWLR 캡스톤

clear; clc; close all;

%% ---------------- 설정 ----------------
FILE      = '';                 % 예: 'C:\Users\sorye\Downloads\twlr_logs\tbal_20261126_152330.csv'
T_RANGE   = [];                 % [] = 스쿼트(seq==3) 구간 자동, 아니면 [시작 끝] [s]
HIP_REF   = [45.5 99.7];        % config.py HIP_REF_DEG (왼쪽, 오른쪽 절대각 → q = abs - ref)
HIP_FRIC  = [2.5 1.7];          % config.py HIP_FRIC [N*m] (왼쪽, 오른쪽. v5.7 부터 좌우 따로)
FS        = 100;                % 다시 샘플링 [Hz]
SMOOTH_S  = 0.05;               % 속도 미분 후 이동평균 [s] (센서 잡음만 지우는 정도)
STUCK_VEL = 0.3;                % 이 속도 [deg/s] 아래면 '멈춤' 으로 봄
MOVE_VEL  = 1.0;                % 명령 속도가 이보다 크면 '움직이라는 중'
CMP_SETTLE = 2.0;               % (비교) KP/KD 바꾼 뒤 이만큼 버리고 [s]
CMP_MIN    = 8.0;               % (비교) 이보다 짧은 설정 구간은 안 셈 [s] (사인 스쿼트 한 왕복 = SQ_PERIOD 8 s)

%% ---------------- 로그 읽기 ----------------
if isempty(FILE)
    [f, p] = uigetfile('*.csv', 'tbal 로그 선택');
    if isequal(f, 0), return; end
    FILE = fullfile(p, f);
end
opts = detectImportOptions(FILE, 'VariableNamingRule', 'preserve');
T = readtable(FILE, opts);
need = {'t_pc','hip_abs_L','hip_abs_R','q_cmd','seq','bal_mode'};
miss = need(~ismember(need, T.Properties.VariableNames));
if ~isempty(miss), error('로그에 열이 없음: %s', strjoin(miss, ', ')); end

t  = T.t_pc - T.t_pc(1);
[t, iu] = unique(t);                      % 같은 시간 중복 제거 (interp1 용)
T  = T(iu, :);

%% ---------------- 구간 고르기 ----------------
if isempty(T_RANGE)
    sq = (T.seq == 3) & (T.bal_mode == 1);
    if ~any(sq)
        error('사인 스쿼트(seq==3) 구간이 없음. T_RANGE = [시작 끝] 으로 직접 정해 줘.');
    end
    d  = diff([0; sq; 0]);
    st = find(d == 1); en = find(d == -1) - 1;
    [~, k] = max(en - st);                % 제일 긴 스쿼트 구간
    T_RANGE = [t(st(k)) + 0.5, t(en(k)) - 0.5];
end
tu = (T_RANGE(1) : 1/FS : T_RANGE(2))';
I  = @(x) interp1(t, x, tu, 'linear');

qc = I(T.q_cmd);                          % 다리 목표 [deg]
qL = I(T.hip_abs_L) - HIP_REF(1);         % 실제 왼쪽 [deg]
qR = I(T.hip_abs_R) - HIP_REF(2);         % 실제 오른쪽 [deg]
eL = qL - qc;  eR = qR - qc;  dLR = qL - qR;

n  = max(1, round(SMOOTH_S * FS));
sm = @(x) movmean(x, n);
vc = movmean(gradient(qc, 1/FS), max(1, round(0.1*FS)));   % 명령 속도 [deg/s] (q_cmd 가 계단식으로 기록돼서 0.1 s 평균)
vL = sm(gradient(qL, 1/FS));
vR = sm(gradient(qR, 1/FS));

hasTau = all(ismember({'hipTL','hipTR'}, T.Properties.VariableNames));
if hasTau, tL = I(T.hipTL); tR = I(T.hipTR); end

%% ---------------- 숫자 ----------------
mov    = abs(vc) > MOVE_VEL;
stuckL = mov & abs(vL) < STUCK_VEL;
stuckR = mov & abs(vR) < STUCK_VEL;
ripL   = rmsv(vL(mov) - vc(mov));
ripR   = rmsv(vR(mov) - vc(mov));

[fL, AL] = ampSpec(vL - vc, FS);
[fR, AR] = ampSpec(vR - vc, FS);
band = fL > 0.5 & fL < 20;
[~, kL] = max(AL(band)); fbL = fL(band); pkL = fbL(kL);
[~, kR] = max(AR(band)); pkR = fbL(kR);

fprintf('\n로그: %s\n구간: %.1f ~ %.1f s\n\n', FILE, T_RANGE);
fprintf('                     왼쪽     오른쪽\n');
fprintf('추종 오차 RMS [deg]   %6.2f   %6.2f\n', rmsv(eL), rmsv(eR));
fprintf('추종 오차 최대 [deg]  %6.2f   %6.2f\n', max(abs(eL)), max(abs(eR)));
fprintf('속도 떨림 RMS [deg/s] %6.2f   %6.2f   (명령 최고 속도 %.1f deg/s)\n', ripL, ripR, max(abs(vc)));
fprintf('속도 떨림 주파수 [Hz] %6.2f   %6.2f\n', pkL, pkR);
fprintf('멈칫 비율 [%%]         %6.0f   %6.0f   (움직이라는데 %.1f deg/s 아래)\n', ...
        100*mean(stuckL(mov)), 100*mean(stuckR(mov)), STUCK_VEL);
fprintf('좌우 차이 RMS / 최대 [deg]  %.2f / %.2f\n\n', rmsv(dLR), max(abs(dLR)));

%% ---------------- 그림 ----------------
cL = [0.16 0.47 0.84];  cR = [0.92 0.41 0.20];  cC = [0.2 0.2 0.2];
fig = figure('Name', '스쿼트 힙 추종', 'Color', 'w', 'Position', [60 40 1200 950]);
tl  = tiledlayout(fig, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s   (%.1f~%.1f s)', strrep(fileparts_name(FILE), '_', '\_'), T_RANGE), 'FontWeight', 'normal');

% 1) 목표 vs 실제
ax1 = nexttile; hold on; grid on;
plot(tu, qc, '-', 'Color', cC, 'LineWidth', 1.8);
plot(tu, qL, '-', 'Color', cL, 'LineWidth', 1.1);
plot(tu, qR, '-', 'Color', cR, 'LineWidth', 1.1);
ylabel('다리 각도 q [deg]');
legend({'목표 q\_cmd', '왼쪽', '오른쪽'}, 'Location', 'best');
title('① 목표 vs 실제 다리 각도  (선이 계단처럼 꺾이면 멈칫)');

% 2) 오차 + 좌우 차이
ax2 = nexttile; hold on; grid on;
plot(tu, eL, '-', 'Color', cL, 'LineWidth', 1.0);
plot(tu, eR, '-', 'Color', cR, 'LineWidth', 1.0);
plot(tu, dLR, '-', 'Color', [0.45 0.25 0.65], 'LineWidth', 1.4);
yline(0, 'k:');
ylabel('[deg]');
legend({sprintf('왼쪽 오차 (RMS %.2f)', rmsv(eL)), sprintf('오른쪽 오차 (RMS %.2f)', rmsv(eR)), ...
        sprintf('좌우 차이 L-R (최대 %.2f)', max(abs(dLR)))}, 'Location', 'best');
title('② 목표 대비 오차와 좌우 차이  (보라 선이 0 에서 멀수록 지그재그)');

% 3) 속도
ax3 = nexttile; hold on; grid on;
shade(tu, stuckL, cL, ax3); shade(tu, stuckR, cR, ax3);
plot(tu, vc, '-', 'Color', cC, 'LineWidth', 1.8);
plot(tu, vL, '-', 'Color', cL, 'LineWidth', 1.0);
plot(tu, vR, '-', 'Color', cR, 'LineWidth', 1.0);
yv = [vc; vL; vR]; yr = [min(yv) max(yv)]; ylim(ax3, yr + [-0.1 0.1] * diff(yr));
ylabel('속도 [deg/s]');
legend({'명령 속도', sprintf('왼쪽 (떨림 %.1f)', ripL), sprintf('오른쪽 (떨림 %.1f)', ripR)}, 'Location', 'best');
title(sprintf('③ 명령 속도 vs 실제 속도  (색칠 = 멈칫: 왼쪽 %.0f%%, 오른쪽 %.0f%%)', ...
      100*mean(stuckL(mov)), 100*mean(stuckR(mov))));

% 4) 토크
ax4 = nexttile; hold on; grid on;
if hasTau
    plot(tu, tL, '-', 'Color', cL, 'LineWidth', 1.0);
    plot(tu, tR, '-', 'Color', cR, 'LineWidth', 1.0);
    ylabel('힙 토크 [N·m]');
    legend({'왼쪽', '오른쪽'}, 'Location', 'best');
    title(sprintf('④ 힙 토크  (마찰 보상 L ±%.1f / R ±%.1f N·m. 방향 바뀔 때 계단처럼 튀면 마찰에 걸렸다 풀린 것)', HIP_FRIC(1), HIP_FRIC(end)));
else
    text(0.5, 0.5, '로그에 hipTL / hipTR 열 없음', 'Units', 'normalized', 'HorizontalAlignment', 'center');
end
linkaxes([ax1 ax2 ax3 ax4], 'x'); xlim(ax1, T_RANGE); xlabel(ax4, '시간 [s]');

% 5) FFT
ax5 = nexttile; hold on; grid on;
plot(fL, AL, '-', 'Color', cL, 'LineWidth', 1.3);
plot(fR, AR, '-', 'Color', cR, 'LineWidth', 1.3);
xline(pkL, ':', sprintf('%.1f Hz', pkL), 'Color', cL, 'LabelVerticalAlignment', 'top');
xlim([0 10]); xlabel('주파수 [Hz]'); ylabel('속도 떨림 크기 [deg/s]');
legend({'왼쪽', '오른쪽'}, 'Location', 'best');
title('⑤ 속도 떨림(실제-명령)의 FFT  (봉우리 = 1초에 몇 번 삐걱하는지)');

[pth, nm] = fileparts(FILE);
out = fullfile(pth, [nm '_squat.png']);
exportgraphics(fig, out, 'Resolution', 130);
fprintf('그림 저장: %s\n', out);

%% ---------------- (v5.7) 힙 KP / KD 설정별 비교 ----------------
if all(ismember({'hip_kp','hip_kd'}, T.Properties.VariableNames))
    sqAll = (T.seq == 3) & (T.bal_mode == 1);
    key   = round(T.hip_kp * 10) * 1000 + round(T.hip_kd * 100);   % 설정이 바뀌면 값이 바뀜
    brk   = [true; diff(key) ~= 0 | diff(sqAll) ~= 0];
    gid   = cumsum(brk);
    R = struct('kp', {}, 'kd', {}, 't0', {}, 't1', {}, 'm', {});
    for g = 1 : gid(end)
        ii = find(gid == g);
        if ~sqAll(ii(1)), continue; end
        a = t(ii(1)) + CMP_SETTLE; b = t(ii(end)) - 0.5;
        if b - a < CMP_MIN, continue; end
        R(end+1) = struct('kp', T.hip_kp(ii(1)), 'kd', T.hip_kd(ii(1)), 't0', a, 't1', b, ...
                          'm', sqMetrics(t, T, a, b, HIP_REF, FS, SMOOTH_S, STUCK_VEL, MOVE_VEL)); %#ok<SAGROW>
    end
    if numel(R) >= 2
        fprintf('==== 힙 KP / KD 설정별 비교 (바꾼 뒤 %.0f s 버림, %.0f s 이상 구간만) ====\n', CMP_SETTLE, CMP_MIN);
        fprintf('  #  구간 [s]       KP    KD  | 오차RMS L/R  | 떨림RMS L/R [deg/s] | 떨림Hz | 멈칫%% L/R | 좌우차(평균 뺀) RMS/최대\n');
        for k = 1 : numel(R)
            m = R(k).m;
            fprintf('%3d  %5.1f~%5.1f  %5.0f %5.1f  | %4.2f / %4.2f  |   %4.2f / %4.2f      |  %4.1f  |  %3.0f / %3.0f  |  %4.2f / %4.2f\n', ...
                k, R(k).t0, R(k).t1, R(k).kp, R(k).kd, m.eL, m.eR, m.ripL, m.ripR, m.pk, m.stL, m.stR, m.dRms, m.dMax);
        end
        fprintf('→ 떨림RMS, 멈칫%%, 좌우차가 작을수록 매끄러움. 버벅/징 소리 나면 그 전 값\n\n');
        lab = arrayfun(@(k) sprintf('%d: KP%.0f KD%.1f', k, R(k).kp, R(k).kd), 1:numel(R), 'UniformOutput', false);
        M = [R.m];
        fig2 = figure('Name', '힙 게인 비교', 'Color', 'w', 'Position', [80 80 1200 640]);
        t2 = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        title(t2, '힙 KP / KD 설정별 스쿼트 매끄러움 (낮을수록 좋음)', 'FontWeight', 'normal');
        x = categorical(lab, lab);
        nexttile; bar(x, [[M.ripL]' [M.ripR]']); grid on; ylabel('[deg/s]'); legend({'왼쪽','오른쪽'}); title('속도 떨림 RMS (삐걱 크기)');
        nexttile; bar(x, [[M.stL]' [M.stR]']); grid on; ylabel('[%]'); legend({'왼쪽','오른쪽'}); title('멈칫 비율');
        nexttile; bar(x, [[M.dRms]' [M.dMax]']); grid on; ylabel('[deg]'); legend({'RMS','최대'}); title('좌우 차이 L−R (지그재그)');
        nexttile; bar(x, [[M.eL]' [M.eR]']); grid on; ylabel('[deg]'); legend({'왼쪽','오른쪽'}); title('추종 오차 RMS');
        out2 = fullfile(pth, [nm '_squat_cmp.png']);
        exportgraphics(fig2, out2, 'Resolution', 130);
        fprintf('비교 그림 저장: %s\n', out2);
    else
        fprintf('(스쿼트 중 KP/KD 를 바꾼 구간이 2개 미만 → 설정별 비교 없음)\n');
    end
end

%% ---------------- 함수 ----------------
function m = sqMetrics(t, T, a, b, ref, fs, smS, stuckV, moveV)
    % 한 구간 [a b] 의 스쿼트 지표 (위 본문과 같은 계산)
    tu = (a : 1/fs : b)'; I = @(x) interp1(t, x, tu, 'linear');
    qc = I(T.q_cmd); qL = I(T.hip_abs_L) - ref(1); qR = I(T.hip_abs_R) - ref(2);
    n  = max(1, round(smS * fs));
    vc = movmean(gradient(qc, 1/fs), max(1, round(0.1*fs)));
    vL = movmean(gradient(qL, 1/fs), n); vR = movmean(gradient(qR, 1/fs), n);
    mov = abs(vc) > moveV;
    m.eL = rmsv(qL - qc); m.eR = rmsv(qR - qc);
    m.ripL = rmsv(vL(mov) - vc(mov)); m.ripR = rmsv(vR(mov) - vc(mov));
    m.stL = 100 * mean(abs(vL(mov)) < stuckV); m.stR = 100 * mean(abs(vR(mov)) < stuckV);
    d = qL - qR; m.dRms = rmsv(d - mean(d)); m.dMax = max(abs(d - mean(d)));
    [f, A] = ampSpec(0.5 * ((vL - vc) + (vR - vc)), fs);
    bd = f > 0.5 & f < 20; fb = f(bd); [~, k] = max(A(bd)); m.pk = fb(k);
end

function [f, A] = ampSpec(x, fs)
    % Welch(4 s 창, Hann, 50% 겹침) 진폭 스펙트럼. 봉우리 높이 = 그 주파수 사인파 진폭
    x = x(:) - mean(x);
    n = min(numel(x), round(4 * fs));
    w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1)); step = floor(n / 2); acc = 0; k = 0;
    for s = 1 : step : numel(x) - n + 1
        seg = detrend(x(s : s + n - 1));
        X = abs(fft(seg .* w)) * 2 / sum(w);
        acc = acc + X.^2; k = k + 1;
    end
    A = sqrt(acc / k); A = A(1 : floor(n/2) + 1);
    f = (0 : floor(n/2))' * fs / n;
end

function r = rmsv(x)
    % rms (Signal Processing Toolbox 없이)
    x = x(:); x = x(~isnan(x)); r = sqrt(mean(x.^2));
end

function shade(t, mask, c, ax)
    % mask 가 true 인 시간 구간을 옅게 색칠
    d = diff([0; mask(:); 0]); st = find(d == 1); en = find(d == -1) - 1;
    yl = [-1e3 1e3];
    for i = 1 : numel(st)
        patch(ax, [t(st(i)) t(en(i)) t(en(i)) t(st(i))], [yl(1) yl(1) yl(2) yl(2)], c, ...
              'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
end

function s = fileparts_name(p)
    [~, s, e] = fileparts(p); s = [s e];
end
